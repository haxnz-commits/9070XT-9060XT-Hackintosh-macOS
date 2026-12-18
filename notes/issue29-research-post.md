Following up with some research. **This isn't a pull request.** We're not asking you to merge anything. These are notes from a few evenings of testing on the Steel Legend (2× DP + HDMI), in case they're useful. Our experimental patches are on the fork only as reference for the findings.

## 1. Hardware video on the RX 9060 XT: Step 7 writes the wrong `vcnrt`

On kernel 0.1.174, RDNA4 Settings "Step 7" (`navi48-gva=1 navi48-vcnrt=2`) gives no hardware decode on this card:
- The VCN powers up (`VCNRT up ... result=0(OK) powered=1`), but the first CREATE fails with `0xe00002d8` (status reads `deadbeef`).
- The service is then quarantined until reboot, and VideoToolbox falls back to software (~12 cores for a 4K aerial).

Since the VCN50 rework, `vcnrt=2` latches `n48vcn50::latchMode(2)`, the "retained 160Hz owner" path (`Navi48Bringup.cpp` around line 2250). `vcnrt=1` latches the classic `n48vcnrt` runtime, which is the path your NAVI44_NOTES record working on a 9060 XT on 25 Nov (kernel 0.1.9).

With `navi48-gva=1 navi48-vcnrt=1`, HEVC decodes on the card: a 1080p clip in 4 s at ~7 % CPU, against 13-17 s in software. The rest of Step 7 is unchanged and works fine (gfxmax/gfxcg/idlex verified).

`installer/n48-settings.sh` on `main` still writes `navi48-vcnrt=2` for Step 7. For Navi 44 cards it might want `1`, though you'll know better than us whether mode 2 is meant to become valid there.

## 2. Display routing (item 5): what decides the A/B crossing

On this card, macOS's display server sends the TV's frames down the pipe whose framebuffer is DP2, and vice versa. The crossing is constant within a boot, and `m6swap` (our local patch) only compensated for it. Here's what we pinned down:

- **The driver's own mapping is consistent.** A log line per display-machine slot shows each `dm+0x88[k]` pipe's `+0x98` framebuffer carries `IOAccelIndex k`: 0 = DP1, 1 = DP2, 2 = HDMI.
- **WindowServer pairs the extra displays with pipes in the order they become usable.** Our MSI on DP2 trains at boot, drops its link once on waking, and relinks ~9.5 s later. The HDMI display is published in that gap, so it comes up first and gets pipe 1.
  - **Test 1:** holding the third display back until DP2's link had been live for 1.5 s gave **zero** crossed surfaces. But the wait outlasted WindowServer's start, `fbpublish` then refuses (status 10, ws-open), and the TV was lost. So this isn't a fix, just the evidence.
  - **Test 2:** `navi48-dp2liveoff=1` (DP2 never reported offline during the drop) did **not** remove the crossing. What counts is when the display is usable, not the online flag.

**The design question we can't answer from outside:** displays are hot-pluggable, so arrival order is never really stable. Any monitor that wakes slowly, or is replugged, gives WindowServer a different pairing. The pipe→port binding is fixed at probe time (slot k = port k), while WindowServer binds pipes to displays at runtime. The surface-ID learning then has to work out the difference after the fact. The robust fix would be to follow the binding WindowServer actually makes: which framebuffer or display each `IOAccelDisplayPipeUserClient2` is opened for. Then pipe → port is known per frame and nothing has to be learned or guessed, for any monitors, any order, any hot-plug. We couldn't watch that binding: the old `ucprobe` instrument is refused in native mode, and its Apple offsets are from an older macOS. You know that code far better than we do.

## 3. Why the remaining flicker happens

With the learned surface table, the flicker we see (one buffer of a display showing another display's picture) comes from WindowServer reallocating its display surfaces at login, at VCN power-up and at the screensaver. Reused IOSurface IDs (lowest-free) then sit in the table under their previous owner until the stale rule frees them. Three experimental patches made it settle within ~3 s on our card:

- **A.** On the two non-main instances, pick the instance by surface size against each OTG's raster. This is close in spirit to your `a990368` gate, and like it, it can't separate same-size displays.
- **B.** Store the IOSurface kernel object with each entry, so a reused ID on a new object replaces the entry at once instead of going ambiguous.
- **C.** Empty the table 3 s after a VCN power change.

They're on branch `m6-routing` of haxnz-commits/9070XT-9060XT-Hackintosh-macOS (with notes, logs and a host test). They're workarounds, so please treat them as illustrations of the failure mode rather than something to merge. The real fix is the per-frame binding above.

Thanks again for the driver and for your work on this card. Happy to run any build or log-only boot that would help.
