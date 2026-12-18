# M6 routing: the Metal side (Navi48Metal.bundle in WindowServer)

Paths are relative to the repo root. Kernel paths: `kernel/navi48-bringup/src/`. Metal paths: `metal/navi48metal/`.
Live data was read from the test Mac on 2026-12-18 at about 18:45, from a WindowServer that started at 18:39:16. That boot had m6swap ON and Metal 297.

## TL;DR

- The bundle never sees a CoreDisplay display ID, framebuffer or pipe. It knows only that an IOSurface is one of
  CoreDisplay's display surfaces (from a backtrace) and the surface's **IOSurface ID**. Every routing decision is
  "IOSurface ID -> instance", looked up in a copy of the kernel's table (`Navi48,M6Surf`).
- The kernel fills that table when WindowServer submits a display transaction on a pipe. The chain is
  pipe+0x98 -> framebuffer -> instance. The table is published with a delay of up to 1 s (rate-limited under m6flip).
- **IOSurface IDs are reused lowest-free.** When WindowServer frees and reallocates display surfaces (login/mode set,
  lock screen and screensaver, VCN power-up, any `displaySetChanges`), a new surface for display B can come back with the
  ID that display A used. The bundle then routes B's frames to A until the kernel sees the ID on B's pipe. After that the
  ID is AMBIGUOUS and nothing more is presented under it. Because each display is static, A keeps B's last picture, or
  shows A's and B's frames by turns. The two MAGs have the same surface sizes (6720x3780 backing, or 3840x2160 at boot),
  so the size gate cannot catch this.
- **Evidence from the live boot:** the bundle saw IOSurface IDs 2, 7, 8, 10 and 12 come back as new surfaces
  ("display surface #N identified" for an ID that had already been identified, at 18:39:38 to 18:39:42). The upstream
  logs show the same reuse: `SEEN ON TWO PIPES` for IDs 2 to 7 just after new 3840x2160 surfaces were allocated (33177600
  B, i29a-bootC line ~2509). The bundle detects the reuse (a classify-cache miss) but tells neither the m6 table nor the
  kernel.
- Fix: when the bundle re-identifies an ID, it marks that ID unknown locally and tells the kernel to forget it. The
  kernel then learns the ID fresh at the next submit, on the right pipe. The sketch is below.
- m6swap (symptom 1, wrong at boot) is a separate fault in the pipe/framebuffer -> instance step (kernel and framebuffer
  areas). The registry is consistent: `Navi48DisplayIndex 2` -> framebuffer with serial 0x80000001 (MAG #2), index 1 ->
  the TV (product 48), XGeom instance 1 = 3840x2160 and instance 2 = 1920x1080. Nothing on the Metal side can swap 1 and
  2. The bundle only follows the table.

## 1. How a frame is attributed to a display

What WindowServer does: CoreDisplay renders into a display surface (a Metal render on an IOSurface). Then it submits
an IOPresentment transaction on that display's pipe. The bundle sees only the Metal half. The kernel sees only the
transaction half.

| Step | Where | What identifies the display |
|---|---|---|
| A surface is a display surface | `Navi48CoreScanout.m:129-169` `n48s_classify` | Format, size and pitch must match the DP plane or an enabled instance's XGeom (`n48_m6x.h:139-171`). The caller backtrace must contain `DisplaySurface…GetMTLTexture` (`Navi48CoreScanout.m:81-103`). **There is no display identity, only "it is some display's surface".** |
| Which instance (encode time) | `Navi48CoreScanout.m:219-247` `n48s_disp_account` -> `n48x_plan_inst` (`n48_m6x.h:219-229`) | `n48m6_find(&N48S.m6, sid)`: the IOSurface ID looked up in the cached kernel table. An unknown ID goes only tentatively to the DP and never to instance 1 or 2. A size gate follows (`Navi48CoreScanout.m:233`, `n48_m6x.h:236-246`). |
| Which instance (completion) | `Navi48CorePresent.m:363-412` -> `n48x_complete_plan` (`n48_m6x.h:253-262`) | The same table, re-read. The frame is presented only if the entry's instance equals the slot's instance. Unknown -> async refresh plus retry, 8 x 3 ms (`Navi48CoreDisplay.m:339-351`), then drop. Metal 237 (`Navi48CorePresent.m:379-392`) presents an unknown FINAL DP frame when no other ACTIVE display has the DP's size. |
| What goes to the kernel | `Navi48CorePresent.m:478` | DP: `N48S.fp(dev, slotId)` (radv `scanout_present`). Instance 1/2: `n48x_k_present(inst, slotId)` = selector 24 `SCANX_PRESENT {inst, tagged slot id, 0}` (`Navi48CoreDisplay.m:284`, ABI `Navi48NativeABI.h:80`). **Only instance + slot are sent: no surface ID and no display.** The kernel flips that instance's OTG to the slot (`dcn/navi48_dcn_scanx.inc:453-467`). |
| Where the table comes from | `Navi48CoreDisplay.m:313-351` (registry `Navi48,M6Surf` on the Metal nub, port set at `Navi48Device.m:724`); parse/store `n48_m6route.h:63-92` | Kernel: `amd/native_disp_flow.h:293-303` (submit hook, `:464`) reads txn+0x28 = pipe, pipe+0x98 = fb, plane-0 IOSurface+0x10 = ID. `pipe_inst` (`amd/native_disp.cpp:189-194`) maps fb -> instance through `m6Fb`. That map is recorded from `Navi48DisplayNub::framebufferOf(index_of_inst(i))` (`amd/native_disp.cpp:480`, `:520-537`; `amd/native_m6_pure.h:47-66`). m6swap is applied in `m6_learn` (`amd/native_disp.cpp:213-225`). |

So the display a frame belongs to is decided once, in the kernel, by which pipe WindowServer submitted the IOSurface
ID on. The bundle uses that decision later, by ID only.

## 2. Where macOS's notion of "which display" is lost or mixed

1. **IOSurface ID reuse (main cause of symptom 2).** `amd/native_m6_pure.h:104-120` already says that IDs are reused
   lowest-free and that a surface freed on one display comes back under the same ID on another. Between the
   reallocation and the new pipe's first learned submit (plus the publish delay, `amd/native_disp.cpp:206-210`
   `pub_rate_admit`), the bundle routes the new surface to the **old** owner:
   - The encode plan uses the old entry (`n48_m6x.h:225-227`). The completion plan sees the same entry, so the frame is
     PRESENTED to the old owner's OTG.
   - Once the kernel sees the ID on the second pipe, the old owner is still live, so the entry becomes
     `kLBecameAmbiguous` (`amd/native_m6_pure.h:203`). From then on neither display presents it
     (`n48_m6x.h:224`, `:257`). The wrong picture **stays** on the old owner's OTG until that display draws again.
   - The entry heals only after the old owner has made 64 submits or the table has counted 256 events
     (`amd/native_m6_pure.h:119-120`, `:143-147`).
   - Frames of correctly mapped IDs interleave with these, which gives the "alternates between its own and the other
     picture" symptom.
   - Triggers: anything that makes WindowServer reallocate display surfaces. Seen: login/mode set (IDs 2, 7, 8, 10, 12
     re-identified at 18:39:38-42 today), lock screen and screensaver, VCN power-up (`local/n48dispguard.sh` comment), and
     un-mirroring.
2. **Identical monitors.** The bundle never uses vendor, model or serial. What matters is that both MAGs have the same
   drawing size. `n48x_classify_mask_s` takes 6720x3780 (and 3840x2160) for both the DP and instance 1
   (`n48_m6x.h:159-171`). `n48x_plan_geom_ok_s` therefore accepts a MAG #1 surface on instance 1 and the reverse
   (`n48_m6x.h:242-246`). The TV is protected only while its surfaces are 1920x1080: 1920x1080 does not fit the 3840 plane
   (`n48x_down_ok` requires the plane width to be under 3840, `n48_m6x.h:156-158`), and 6720x3780 does not fit 1920x1080
   (more than 2x). If the TV ever runs a HiDPI mode (3840x2160 backing), all three sizes collide.
3. **The same IOSurface on two pipes** (wallpaper or lock-screen sharing, a real mirror): it becomes AMBIGUOUS and is
   never presented, which fails closed (a frozen display, never the wrong picture). Hardware mirror is handled by the
   guard (`hwmirror`).
4. **UUID change or `displaySetChanges`:** these reach the bundle only indirectly, as new surfaces that reuse IDs (point
   1) and, for a size change, as a revoke plus an XGeom update (`n48_m6x.h:107-120`). The bundle has no reconfiguration
   hook.
5. **Metal 237 at boot** (`Navi48CorePresent.m:382-383`): the "another display has the DP's size" test counts only
   **ACTIVE** instances. Before instance 1 is acquired (it is acquired lazily), unknown 3840x2160 FINAL frames are
   presented on MAG #1 even when they are MAG #2's. Seen at 18:39:36: "final frame #1..#5 ... surface 4/5/7 ...
   presented".
6. **R3 re-copy** (`Navi48CoreScanout.m:314-342`): looks the surface up again by ID 1 s later (`IOSurfaceLookup(sid)`,
   `:326`). If the ID was reused in between, the copy is the wrong surface. The window is small.

## 3. Can user space tell the kernel exactly which display a present is for?

- **Not cheaply, and it is not needed for the attribution itself.** The authoritative display -> surface fact is the
  transaction WindowServer submits. The kernel already reads it (pipe -> fb), and that is macOS's own decision.
- In the bundle the only handle is CoreDisplay's `DisplaySurface` C++ object, which appears in the backtrace. Reading
  its display ID would mean guessing private layout, so that is ruled out.
- Untested idea: log `IOSurfaceCopyAllValues` / the `IOSurfaceName` of a display surface when it is identified (in
  `n48s_classify`). If CoreDisplay tags its surfaces with a display ID, that ID -> CGDirectDisplayID (dispctl:
  0x1a733080 / 0x1a733081 / 0x20c00c02) -> IOFramebuffer -> `Navi48DisplayIndex` -> instance would give an independent
  cross-check. This is only a diagnostic.
- What user space **does** know and the routing throws away: **when an ID starts naming a new surface**. The
  classify-cache miss in `n48s_classify` (`Navi48CoreScanout.m:136-159`) already handles this for the HDR/final-pass
  flags (`:158` "A new surface under an old id: its role is learnt again"). It does not handle it for the m6 table.
  This is the information to send to the kernel.

## 4. Unknown surfaces and Navi48M6Reset

- **Unknown ID:**
  - At encode time it is planned TENTATIVELY to instance 0 only (DP-size gate), never to 1 or 2 (`n48_m6x.h:223`).
    `n48m6_gate` counts it as `gate_tentative`.
  - At completion: an async registry refresh, then a requeue after 3 ms, up to 8 tries (`Navi48CorePresent.m:394-399`),
    then DROP (`n48s_m6_skip_locked`, `Navi48CoreDisplay.m:353-358`).
  - Metal 237 exception: when no other ACTIVE display has the DP's size, a FINAL frame is presented on the DP.
  - If the table later says instance 1 or 2, the tentative DP frame is dropped and noted for an R3 re-copy into that
    instance at the 1 s tick.
  - A tentative frame is always a full copy and never the chain head (`n48_m6x.h:288-292`).
- **Navi48M6Reset** (`Navi48UserClient.cpp:727` -> `n48disp_m6_request_reset`, `amd/native_disp.cpp:659-666`):
  - The request is only a flag. It runs at the next `n48disp_m6_flush`, which is called from Status2 or the DP 1 s
    status, so within about 1 s.
  - `reset_table` empties the table (`amd/native_m6_pure.h:232-245`). The generation is not reset (`PubGate`,
    `:461-479`), so the republished empty blob is newer and the bundle stores it (`n48m6_store`, `n48_m6route.h:85-90`).
    Staleness is seen through Status2 out[0] (`dcn/navi48_dcn_scanx.inc:493`, `n48m6_table_stale`).
  - After that every ID is unknown. DP-size frames go tentatively to the DP. Instances 1 and 2 get no new frame until
    the kernel relearns that pipe's IDs from its next submit.
  - **A static display keeps showing whatever its OTG last scanned until it redraws.** A reset clears the table, not
    the picture.
  - The reset works because it throws away the stale reused-ID entries and the AMBIGUOUS ones. That supports the
    reuse explanation.

## 5. Minimal fix

### Step 0 (diagnostic only, no behaviour change)

In `n48s_classify`, on a positive identification of an ID already in `N48S.sg[]`, or already in `N48S.m6`, with a
different base, size or alloc, log this:
`m6: IOSurface %u REBORN (was WxH base, now WxH base); table says instance %u`.
Reproduce the problem (lock screen, screensaver, `navi48-vcnrt=1` login). Every wrong-monitor episode should follow a
REBORN line whose old instance is the monitor that shows the wrong picture.

Today the cache misses twice in a row for the same live surface (#1/#2 both id 1). This is probably two texture
wrappers with a different base or alloc. Step 0 also shows whether the check needs to ignore an immediate repeat.

### Metal side (`n48_m6route.h`, `Navi48CoreScanout.m`, `Navi48CoreDisplay.m`)

```c
/* n48_m6route.h: a reborn ID is UNKNOWN until a table newer than the moment it was reborn is stored */
#define N48M6_MAXQ 8u
/* in n48m6_t: */ uint32_t qsid[N48M6_MAXQ], qgen[N48M6_MAXQ]; uint32_t nq;
static inline void n48m6_forget(n48m6_t *s, uint32_t sid) {        /* drop the entry + quarantine the id */
    for (uint32_t i = 0; i < s->n; i++) if (s->e[i].id == sid) { s->e[i] = s->e[--s->n]; break; }
    uint32_t k = 0; while (k < s->nq && s->qsid[k] != sid) k++;
    if (k == s->nq) { if (s->nq < N48M6_MAXQ) s->nq++; else k = 0; }  /* shortcut: 8 slots, overwrite slot 0 when full */
    s->qsid[k] = sid; s->qgen[k] = s->gen;
}
/* in n48m6_find, before the loop: */
for (uint32_t k = 0; k < s->nq; k++) if (s->qsid[k] == sid && (!s->have_gen || (int32_t)(s->gen - s->qgen[k]) <= 0)) return 0;
/* in n48m6_store/n48m6_parse after a successful store: drop quarantines whose qgen is older than the new gen;
   n48m6_store must also carry dst's qsid/qgen/nq over (it copies e[] / n / gen only). */
```

```c
// Navi48CoreScanout.m, n48s_classify, next to the line-158 "new surface under an old id" handling (N48S.mu held):
if (ok && N48S.m6.latch && n48m6_find(&N48S.m6, sid)) {   // or: N48S.sg[] holds sid with another base/size
    n48m6_forget(&N48S.m6, sid);
    n48s_m6_forget_note(sid);   // new, Navi48CoreDisplay.m, same pattern as n48s_fmt_note (:202-213):
                                // N48X.call(dev, N48N_SEL_SCANX_PRESENT, {0, sid, 0x400}, 3, ...) ; failures counted, never fatal
}
```

```c
// Navi48CorePresent.m:383 (Metal 237): count enabled instances, not only ACTIVE ones
if (d && N48XI(xi).enabled && N48XI(xi).sm.state != N48DF_OFF && d->w == N48S.pw && d->h == N48S.ph) same = 1;
```

### Kernel side

- `Navi48NativeClient.cpp:375`, before the slot-format call: if `si[0] == 0 && si[2] == 0x400`, call
  `n48disp_m6_forget((uint32_t)si[1])` and return success. Keep the same admission as the format note
  (`n1c_scan_slot_format`: sess_hello, app_refused, scan_foreign).
- `amd/native_m6_pure.h`: add `forget_surface(SurfTable&, id)`. It uses the `busy` CAS like `touch_surface`, and does an
  `ent_fill`-style clear of the one entry: compact it by moving the last entry into its slot and decrementing `n`.
- `amd/native_disp.cpp`: `n48disp_m6_forget` calls `forget_surface`, then `m6_publish_now()`. This bypasses the rate
  limit so the generation advances at once.
- Optional hardening: in `learn_surface`, store the IOSurface kernel pointer with the entry. The same ID with a
  **different pointer** on another pipe becomes `kLReplaced`, not `kLBecameAmbiguous`. This fixes the false "SEEN ON TWO
  PIPES" from the kernel side alone. It needs `m6_learn_flow` (`amd/native_disp_flow.h:293-303`) to pass `surf` down.
  Do not dereference the stored pointer, only compare it.

### Why this is enough

- The reused ID is never presented under its old mapping.
- The new surface's frames are unknown for one transaction. They take the existing tentative, retry and R3 paths.
- The kernel relearns the ID on the pipe WindowServer actually uses.
- m6swap and the slot -> instance question are separate (see the TL;DR).

### How to verify

- Host tests: add cases to `test-m6route.c` and `test-m6x.c`:
  - forget then find returns unknown;
  - a stored table with the same generation keeps it unknown;
  - a stored table with gen+1 makes it known again;
  - the quarantine survives an older or out-of-order store.
- Kernel: a `forget_surface` case in `tests/native_disp_test.cpp` section N.
- Run with `make test-metal` (`metal/navi48metal/run-host-tests.sh`) and the kernel tests.
- On the Mac, with m6swap ON and `n48dispguard` disabled (`touch /usr/local/navi48/local/no-dispguard`):
  - lock and unlock, run the screensaver, log in with `navi48-vcnrt=1`;
  - expect REBORN and forget lines, no `SEEN ON TWO PIPES`, `inst_mismatch` not growing, and no wrong pictures without
    `dispctl m6reset`;
  - watch `log show --predicate 'eventMessage CONTAINS "Navi48Metal: m6"'` and the per-instance counter lines.

### Risks

- A false REBORN (the same live surface missing the cache) makes that ID unknown until the next submit. Expect about one
  frame retried or dropped per event, or a static display not redrawn until its next frame. Step 0 measures how often
  this happens.
- The forget note runs while `N48S.mu` is held, the same way the format note does: one ioctl per re-identification,
  which is rare.
- An older kernel refuses word 0x400. Then the quarantine lifts at the next table change and today's behaviour returns
  (it degrades, it does not break).
- A forget that races a learn on another pipe: the learn wins the `busy` CAS, and the forget runs after it. The
  identification precedes the first render, so the order is normally forget first, then learn.

## Build and install

- Build: `metal/navi48metal/build.sh [clean-out-dir]` (zsh, x86_64, ad-hoc signed). It needs the RADV dylib
  (`N48_RADV_LIB`, default `~/navi48-native/mesa-mac/build-x86_64/...`, **missing on this Mac**) and the metal2vulkan
  `libn48xlate.dylib` (`N48_M2V_DIR`). The output is `Navi48Metal.bundle` plus `Navi48Metal.bundle.tar`
  (`build.sh:318-345`).
- Host tests: `make test-metal` -> `metal/navi48metal/run-host-tests.sh` (includes test-m6route.c and test-m6x.c).
- Install on the test Mac:
  - `/Library/GPUBundles/Navi48Metal.bundle` is a link to
    `/System/Library/CoreServices/CoreTypes.bundle/Contents/Library/RDNA4/Navi48Metal.bundle`. The real copy is
    `.Navi48Metal.bundle.real`. The installed version is CFBundleVersion 297.
  - The supported route is the installer: sign with the Mac's key (`installer/n48-sign.sh sign …`), then
    `installer/n48-install-root.sh update <efi> <release-dir>`. That copies to the system volume and makes a boot
    snapshot (`installer/README-INSTALL.md:85-100`).
  - The boot guard re-points the link at every start, so a link swap by hand lasts only until the next restart.
  - WindowServer loads the bundle at its start, so log out or restart after installing.

## Not checked

- I did not run the host tests or the build.
- The kernel-pointer hardening and the IOSurface-name diagnostic are untested ideas.
- I did not confirm why VCN power-up causes surface reallocation.
