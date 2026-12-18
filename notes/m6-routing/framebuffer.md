# M6 routing: framebuffer layer (index <-> connector <-> instance <-> OTG)

Scope: which IOFramebuffer drives which output, whether the kernel's framebuffer map matches it, and what at run time makes
macOS rebuild its per-display surfaces. Sources: the branch `m6-routing`, the three logs in this folder, and a read-only `ioreg` /
`dispctl` on the test Mac (18 Dec 2026, current boot, m6swap=1).

## Headline

- **There is no index/instance mismatch at the framebuffer level.** The README hypothesis "index 1 = DP2 / instance 1,
  index 2 = HDMI / instance 2" is the wrong way round. On this card **display index 2 = monitor A = instance 1 = OTG1 = DP2 (MAG #2)** and
  **display index 1 = monitor B = instance 2 = OTG2 = HDMI (TV)**. The kernel's map uses that same table (by index, not by slot order), and
  the live registry agrees.
- So `navi48-m6swap` is **not** making up for a wrong framebuffer map. In the swap-off boot the learner tags each pipe with the right
  instance (`slot 1 = fb of index 2 -> instance 1`, which is OTG1/DP2). The swap therefore hides a fault **after** the learner (instance
  -> plane / present, which is the Metal and kernel scanout side) or **before** it (WindowServer sending a display's frames to another
  display's pipe). It does not fix the map itself.
- Two framebuffer-side things still matter: (a) runtime **connect-change and mode-set events on the DP2 framebuffer** make WindowServer
  rebuild that display's surfaces, and the reused IOSurface IDs make the table go stale (symptom 2). The DP2 redraw kick can keep this
  going in a loop. (b) The hdmi3c patch never told the DP2 hot-plug watcher that it owns PHY C.

## 1. The IOFramebuffers and what each drives

RDNA4FB publishes **one** IOFramebuffer. The other two come from the aux kext (Navi48Accel, class `Navi48Framebuffer`), one per
`Navi48DisplayNub` the bring-up kext publishes.

| IOFramebuffer (live ioreg) | Navi48DisplayIndex | kernel instance | OTG / plane | connector / PHY | display (dispctl) | IOAccelIndex (pipe slot) | IOFramebufferOpenGLIndex |
|---|---|---|---|---|---|---|---|
| AMDRDNA4FB (RDNA4FB) | none | 0 (DP) | OTG0 / HUBP0 | DP1, PHY A, AUX0 | MAG #1, serial 1, 3360x1890 main | 0 | 2 |
| Navi48Framebuffer id 0x630 | 2 | 1 (monitor A) | OTG1 / HUBP1 (+HUBP3 paired at 4K) | DP2, PHY B, AUX1 (real conn 1) | MAG #2, serial 0x80000001, 4K, pixel count 8888000 | 1 | 0 |
| Navi48Framebuffer id 0x710 | 1 | 2 (monitor B) | OTG2 / HUBP2, DIG2 / SYMCLKC / UNIPHY_C | HDMI, PHY C, DDC2 | TV, product 0x30, 1080p | 2 | 1 |

Where this is decided:
- Index <-> instance <-> OTG <-> DDC, the one table: `kernel/navi48-bringup/src/Navi48DisplayOps.h:31-33` (index 1, OTG2, DDC 3),
  `:47-49` (index 2, OTG1, DDC 2), `:58-59` (INST_MONA=1, INST_MONB=2, with the comment "monitor A is INSTANCE 1 but display INDEX 2"),
  `:146-161` (the geometry rows and `inst -> index`). The same file is mirrored in `accel/navi48accel/src/Navi48DisplayOps.h`.
- The kernel m6 view of the same table: `kernel/navi48-bringup/src/amd/native_m6_pure.h:49-56`. `index_of_inst` / `inst_of_index` come
  from Navi48DisplayOps.h, with static_asserts that the two agree.
- The nub publish (which instance gets which index): `fbpublish 1 (instance 1 -> display index 2, OTG1)` and `fbpublish 2 (instance 2 ->
  display index 1, OTG2)` (i29a boot C lines 1726-1729 and 2068-2073; ours lines 1645 and 2039: index 2 = 3840x2160 plane, index 1 = 1920x1080).
- The aux framebuffer binds to its nub by `IOPropertyMatch {"Navi48DisplayIndex"=N}`, and `n48_provider_index(provider)`:
  `accel/navi48accel/src/Navi48Accel.cpp:892-963`.
- The hdmi3c instance-2-on-PHY-C row: `kernel/navi48-bringup/src/dcn/navi48_disp2.h:2173-2178` (`n48d2_insts[2]`, chosen by
  `n48d2_monb_on_c`), connect/off on PHY C `:954-1010`, DDC line 2 for index 1 `Navi48DisplayNub.cpp:468`, and the switch
  `Navi48BringupNativeBoot.inc:589-603`.
- DP2 on OTG1: `kernel/navi48-bringup/src/dcn/navi48_dp2.inc:2-6` ("driven from pipe 1 (OTG1 ...)"), `:492-506`
  (`DIG_SOURCE_SELECT = OTG1`).
- RDNA4FB's own display is the first valid connector EDID (AUX0), with no retake because both MSI monitors are 4K:
  `framebuffer/rdna4fb/src/framebuffer.cpp:814-1068`. It publishes `EDID,AUX0`, `EDID,AUX1` and `EDID,DDC2` for every connector
  (`:1061-1064`). It does not drive OTG1 or OTG2 itself, and its `getConnectionCount()` is 1 (`framebuffer_attributes.inc:84`).
- IOAccelIndex is stamped on each framebuffer by Apple's `IOAccelDisplayPipe::init(..., IOFramebuffer*, index)`, which takes the
  pipe's index argument (`kernel/navi48-bringup/src/apple/Navi48AccelPeer.cpp:513-530`). WindowServer reads it to pick the pipe.

EDID and serial: DP2's nub publishes its own link EDID (v17 standby stand-in check, `Navi48DisplayNub.cpp:498-502`). Its serial
byte 15 gets bit 7 flipped when it equals `EDID,AUX0` (v18/v18b, `:503-513`). Live: `DisplaySerialNumber` is 1 on MAG #1 and 0x80000001 on MAG #2,
so macOS keeps them apart, as dispctl shows (units 0/1/2, `hwmirror 0`). Nothing in the EDID path depends on index order.

## 2. Is "monitor A = index 2, monitor B = index 1" right, and does m6swap only make up for a fixed mismatch?

Yes, it is right. The framebuffer map is built **by display index**, not by slot order:

- `m6_collect_fbs` (`kernel/navi48-bringup/src/amd/native_disp.cpp:475-483`): `fb[0] = find_fb()` (RDNA4FB).
  `fb[inst] = Navi48DisplayNub::framebufferOf(index_of_inst(inst))`, so fb[1] = framebufferOf(2) and fb[2] = framebufferOf(1).
- `framebufferOf(index)` returns the `Navi48Framebuffer` child of `gNub[index-1]` (`Navi48DisplayNub.cpp:607-626`).
- `m6_record_map` logs it as "DP, monitor A, monitor B" = fb[0..2] (`native_disp.cpp:521-538`). The i29a line "map slot 1 (... 1 monitor
  A/index 2, 2 monitor B/index 1)" means **map slot = instance**. It is not a pipe slot.
- At submit time the hook reads pipe+0x98 and looks it up in that map (`native_m6_pure.h:58-66`, `inst_of_fb`).

In i29a boot C (swap off) the pipe whose fb is the index-2 framebuffer (DP2) is tagged instance 1, and instance 1 is OTG1, which is DP2.
**That is the correct answer, yet the picture was wrong.** So the slot -> instance step is not the bug, and the upstream hypothesis
("follows slot order instead of the framebuffer index") does not hold. m6swap moves DP2-pipe surfaces to instance 2 (OTG2/HDMI plane) and
vice versa, and that gives the right picture. So something between "surface tagged instance N" and "pixels on OTG N" is crossed, or
WindowServer gives the TV's frames to DP2's pipe. Both are outside RDNA4FB:

- The present side (metal.md / kernel.md): the instance -> scanx descriptor (`dcn/navi48_scanx_flow.h:75-95`, kDescMonA = HUBP1/OTG1,
  kDescMonB = HUBP2/OTG2, which looks right), the Metal bundle's geometry classifier (`metal/navi48metal/n48_m6x.h:136-168`), and the
  `Navi48,XGeom` blob (`navi48_dcn.cpp:2715`).
  **Geometry cannot tell the displays apart here:** DP1 and DP2 are both 3840x2160 with a 15360-byte row (ours), and in i29a DP2 and the TV were
  both 1920x1080. Every display surface matches two instances, so the learned table is the only thing that tells them apart. A wrong or
  stale entry shows up on screen at once.
- Worth one check by the kernel agent: the boot log shows the main-display connector exchange `exchange 1<->0 ON` (ours line 25), and DP2
  "connector 1 (accessor number 0)" (line 2086). Confirm that DP2's DIG (`regs(conn_virt(1))`) has `DIG_SOURCE_SELECT = 1` (OTG1). Also confirm that DIG2
  (hdmi3c, `FE_CNTL = 2`, ours line 1852) is the only DIG fed by OTG2, by reading DIGx_FE_CNTL for x = 0..3 with swap off. If OTG1 and OTG2
  each reach the other's PHY, m6swap would be making up for a fixed hardware cross-wire, and the right fix is in the DP2/hdmi3c route.

So: m6swap makes up for a **fixed** mismatch only if that hardware check finds a cross-wire. The framebuffer and instance tables give
it nothing to make up for.

## 3. Runtime events that change framebuffers or modes (and make the learned table go stale)

No IOFramebuffer is ever re-published or reordered at run time: the nubs are published once at boot (`fbpublish`), and
RDNA4FB has no hot-plug path of its own. These events still make WindowServer rebuild a display's surfaces. IOSurface IDs are reused
lowest-free, so the IDs show up on other pipes (the `SEEN ON TWO PIPES -> AMBIGUOUS` bursts):

1. **DP2 connect-change** (`n48fb_dp2_notify` -> `Navi48Framebuffer::connWatch` -> IOGraphics `processConnectChange` -> `takeChange`
   reloads the snapshot and mode list): `accel/navi48accel/src/Navi48Accel.cpp:1464-1500`. It comes from `live_notify`
   (`kernel/.../dcn/navi48_dp2_live.inc:20-25`) on:
   - hot-plug unlink / relink (ours lines 2075 OFFLINE gen 2 and 2088 online gen 3, both **before** the map is recorded),
   - the live EDID swap / adoption (i29a boot C line 2268-2269: "snapshot now carries another display", while the table is learning),
   - **the redraw kick** `navi48_dp2_hotplug.inc:96-99`: "no frame of the display reached the slot within 3 s" (ours line 2277,
     gen 4). It fires when `gSX[1].acquired` (instance 1's scanout) saw no frame. If DP2's surfaces are tagged with the wrong instance or
     are ambiguous, instance 1 gets no frames, so the kick bumps the generation, WindowServer rebuilds, and more IDs move: a loop that
     keeps itself going.
2. **Mode set on the DP2 framebuffer** (WindowServer applies the HiDPI "looks like" mode): ours line ~2445 `set_mode 0x301 -> drawing-size
   step 3`, followed by `surface 12 SEEN ON TWO PIPES`.
3. **VCN power-up** (`VCNRT up`, DCF DFS 19/19 -> 19/b, ours line 2616): none of the framebuffer objects change. The OTG rates are the same
   before and after (59674 / 59994 mHz on all three OTGs). The swap seen at login is not a framebuffer event: it comes from
   WindowServer/VideoToolbox allocating new surfaces (VTDecoderXPCService opens just before it, plus the 6720x3780 shadow IOSurface 33),
   which reuse freed IDs. The guard's m6reset fixes it because the IDs are relearned.
4. **Screensaver / lock screen** (WallpaperAerials opens repeatedly, ours lines ~2490-2510): it adds and removes full-screen surfaces
   on every display, so IDs churn the same way. Display sleep goes through `setAttributeForConnection(kConnectionPower)` / `fb_power_attr`
   (`Navi48Accel.cpp:1547`) and does not touch the map either.
5. Hardware mirror on and off (symptom 3): the same display surfaces go to two pipes, so they become AMBIGUOUS by design.

## hdmi3c / DP2-slot patches: index or instance faults found

- `408d45b` (hdmi3c) keeps instance 2 = index 1 everywhere: the nub, DDC line 2, `n48d2_insts[2]`, and the templates 16-18 for crtc 2. **No index
  mismatch.**
- **A gap it left:** the DP2 hot-plug watcher still treats connector 2 (HDMI on PHY C, now owned by instance 2) as a place the DP2 slot may
  relink to. Ours line 1999-2001: `DP2 hot-plug: connector 2 has a sink -> op 16 ... rc 7 reason 3 reg 0x57c5 value 0x1`. It was refused only
  because DIG2's back end was already enabled. `conn_allowed()` (`dcn/navi48_dp2.inc:91`) does not check `n48d2_monb_on_c`. If that
  precheck ever passes (for example during an HDMI blank or power-down), OTG1 (DP2's pixels) would be driven onto PHY C, which would put
  DP2's picture on the TV. Not the cause of symptom 1, but a real hazard.
- `5465f5e`/`76885d4`/`3be7071`/`434a504` (EDID cache, stand-in, distinct serial) only change the EDID bytes of the index-2 nub.
  They do not change any index.

## 4. Fix (sketch), checks, risks, what to rebuild

All of these are **kernel-only** (Navi48Bringup). RDNA4FB needs no change, so no new "Allow" is needed.

A. Keep the single authoritative mapping that already exists (`Navi48DisplayOps.h` -> `native_m6_pure.h`). Do not add a second one.
   Correct the README's index/instance statement. Before changing any routing code, find where the crossing happens with swap off
   (section 2 hardware check + metal.md).

B. Stop the table going stale on the events that rebuild surfaces. This puts the guard into the kernel and removes the 5 s polling delay:

```diff
--- a/kernel/navi48-bringup/src/dcn/navi48_dp2_live.inc
+++ b/kernel/navi48-bringup/src/dcn/navi48_dp2_live.inc
@@ void live_notify(const char *what) {
     live_publish(what);
     ::n48fb_dp2_notify(gLive.gen, gLive.online ? (uint32_t)N48_DCS_ONLINE : 0u);
+    ::n48disp_m6_request_reset();      // WindowServer rebuilds this display's surfaces: the IDs it reuses must be relearned
 }
```
   (`n48disp_m6_request_reset` is in `amd/native_disp.h:40`. It is applied at the next flush, `native_disp.cpp:661-666`. Add the same call
   to the aux `set_mode` path ("drawing-size step recorded") and to the VCN up/down transition, so `local/n48dispguard.sh` only has to
   handle hwmirror.)

C. Stop the redraw kick from feeding the loop while the m6 table is the reason instance 1 is starved. For example, skip
   `kick_tick` when `n48disp_m6_gen()` changed during the last 3 s, or allow only one kick per boot when m6 is latched
   (`navi48_dp2_hotplug.inc:96`).

D. Close the hdmi3c gap:
```diff
-inline bool conn_allowed(uint32_t real) { return !amdgpu::gPortsIrregular && conn_ok(real, ...); }
+inline bool conn_allowed(uint32_t real) { return !amdgpu::gPortsIrregular && !(::n48d2_monb_on_c && real == 2u) && conn_ok(real, ...); }   // PHY C belongs to instance 2
```

Checks: (1) with swap off, read DIGx_FE_CNTL / DIGx_STREAM_MAPPER (x = 0..3) and HUBP1/HUBP2 surface addresses against the
nub apertures (index 2 = 0x...3990000, index 1 = 0x...78f0000). (2) Boot with B+C+D and m6swap still on: the log should show a "surface
table RESET" right after each "DP2 live ... generation N", and no `SEEN ON TWO PIPES` burst lasting more than about 1 s at login with vcnrt=1 or while the
aerial screensaver runs. (3) `ioreg -c IOFramebuffer` again: the IOAccelIndex / Navi48DisplayIndex pairs are unchanged.

Risks: B resets more often. Each reset fails closed (unknown surfaces are not presented) for a few frames, so a brief stale frame
on the extra displays is possible. C may delay recovery of a DP2 that truly has no frames after a replug. D only takes effect when hdmi3c is on.
None of these fixes symptom 1 by themselves if section 2's hardware check finds a cross-wire.

Rebuild: Navi48Bringup only (dp2 .inc files and live.inc). The aux kext (Navi48Accel) and RDNA4FB are unchanged. The Metal bundle is unchanged
unless metal.md finds the crossing there.

Not checked: the order of the display machine's pipe array (dm+0x88[i]) against IOAccelIndex. The two appear consistent (pipe 0x1000
-> RDNA4FB, 0x1400 -> index 2 fb, 0x1800 -> index 1 fb, IOAccelIndex 0/1/2), but I read no registers.
IOFramebufferOpenGLIndex is in a different order (DP2 0, TV 1, DP1 2). That is harmless unless the Metal bundle keys anything on it, and I
found no use of it.
