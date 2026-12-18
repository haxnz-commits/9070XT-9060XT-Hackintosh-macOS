Following up with the code side of the last notes. **This is not a pull request.** It's a write-up of what we changed on our own card and why, in case any of it is useful. Everything is on our fork (branches [`video-9060xt`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/tree/video-9060xt) and [`m6-routing`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/tree/m6-routing)), one commit per step, including the experiments that failed. The base is your 0.10.2 / kernel 0.1.174 plus our DP2 patches.

**Result on the Steel Legend** (MSI MAG 274UPF on DP1 and DP2, 1080p TV on HDMI): all three displays come up and stay on their own pictures, and hardware video works. The boot now looks like an ordinary macOS boot: no swapped screens and no flicker after login.

## Hardware video (RX 9060 XT): `vcnrt=1` instead of `vcnrt=2`

No code change, only the NVRAM value (notes: [`328e916`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/328e916), [`db15bfc`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/db15bfc)).
- **What happens with `vcnrt=2`:** since the VCN50 rework it latches `n48vcn50::latchMode(2)`, the "retained 160Hz owner" path. On this card the first CREATE fails (`0xe00002d8`, status `deadbeef`), the service quarantines, and VideoToolbox decodes in software.
- **What `vcnrt=1` does:** latches the classic `n48vcnrt` runtime, the path your NAVI44_NOTES record working on a 9060 XT on 25 Nov. HEVC then decodes on the card.
- **Step 7 otherwise:** it runs with `vcnrt=1` instead (gfxmax / gfxcg / idlex), and all of it works.
- **The one-line fix on your side:** `installer/n48-settings.sh` still writes `navi48-vcnrt=2` for Step 7.

## Display routing (#29 item 5)

### What we measured

- [`d214475`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/d214475) (log only): the driver's own map is consistent. `dm+0x88[k]` → `+0x98` framebuffer → `IOAccelIndex k` for k = 0, 1, 2.
- [`7ed9fec`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/7ed9fec) (log only): a page-safe dump of a submit transaction and of its pipe object.
  - **What's there:** the only identity is `txn+0x28` = the pipe. The pipe holds `+0x98` = its framebuffer and `+0x284` = its index. No CG display ID or registry ID appears anywhere.
  - **So:** WindowServer's choice of display reaches the kernel only through the pipe it submits on.
  - **A warning:** our first version, [`6cbde13`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/6cbde13), read past the object's first page with the plain `rd64` and panicked. Reverted in [`a57c5e9`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/a57c5e9).
- **Where WindowServer's frames actually went** (one boot): pipe 0 carried MAG #1, pipe 1 (DP2's framebuffer) carried the TV's 1920x1080 surfaces, and pipe 2 (the TV's framebuffer) carried MAG #2's 4K surfaces. No static index fits that. `IOAccelIndex` puts the TV on 2, and `IOFramebufferOpenGLIndex` (2 / 0 / 1) puts MAG #2 on 0.

### The cause

WindowServer hands out pipe 0, 1, 2 in the order the displays become usable, meaning announced **and** link live. The driver assumes pipe *k* = port *k*.

That holds on most setups. On ours, the MSI on DP2 trains at boot, drops its link once while waking, and relinks ~9.5 s later. The HDMI display is published in that gap, so it becomes usable second and gets pipe 1. Two experiments confirmed it:
- **Publishing the third display only after DP2 was live** ([`23ddd80`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/23ddd80)): zero crossed surfaces. But the wait outlasted WindowServer's start, `fbpublish` then refused with status 10 (ws-open), and the TV was lost. Reverted in [`46fe633`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/46fe633).
- **`navi48-dp2liveoff=1`:** DP2 was never reported offline during the drop, and the crossing remained. So the online flag isn't what counts; the live link is.

Hot-plug shows the same problem: any display that arrives late, or is replugged, changes the order. So the mapping has to follow the arrival order, not the port order.

### The fix: map pipes by arrival order

- **E** [`18eff03`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/18eff03), with the order fix in [`27b4136`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/27b4136):
  - **The arrival list:** the driver records the order in which its displays become usable. Slot 0 is the boot display. The HDMI display counts at its `fbpublish`. DP2 counts at its `fbpublish` if `dp2e::gLinkLive`, otherwise when the hot-plug watcher's relink reports the link live.
  - **The mapping:** `pipe_inst()` maps `dm+0x88[k]` to the k-th usable display. Until that display has arrived, the slot is filled by elimination.
  - **Old workarounds:** `m6swap` is no longer applied, and the size rule (A below) only cross-checks.
  - **Off switch:** `navi48-m6arrive=0` turns all of this off.
  - **Result:** the arrival order logs as `TV -> pipe 1, MAG #2 -> pipe 2`, with 0 cross-check disagreements and 0 ambiguous entries.
- **Table resets.** Pipes map correctly from the start, but WindowServer still allocates surfaces while it sets up its displays and again at each login. Entries learned around those moments can sit on the wrong display. Three resets clear them:
  - **E3** ([`aa460f0`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/aa460f0), [`27b4136`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/27b4136)): one reset 1.5 s and one 6 s after the order is complete, requested at adopt, because both extra displays had usually arrived before the map existed.
  - **C** ([`b87e7ba`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/b87e7ba), [`9a389c0`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/9a389c0)): one reset 3 s after a VCN power change. That coincides with the login reallocation.
  - **Our local display helper** ([`aaf3199`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/aaf3199), user space): one reset 1 s after each console login.
  - **What happens without them:** [`3ff438c`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/3ff438c) dropped all resets, and MAG #2 never settled.

### Smaller pieces (still in, mostly superseded by E)

- **B** [`12e00ee`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/12e00ee):
  - **What it does:** `SurfEnt` stores the IOSurface kernel object. A known ID seen with a different object is a new surface, so it replaces the entry at once instead of waiting 64 submits / 256 events or going AMBIGUOUS. The same object on two pipes (a real mirror) still follows the old rule.
  - **Host test:** `kernel/navi48-bringup/tests/m6_objreuse_test.cpp`.
- **A** [`e136c0f`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/e136c0f):
  - **What it does:** picks monitor A or B by surface size against each OTG's raster, using the read-only `n48dcn::otgRaster()`. It's close to your `a990368` gate.
  - **Current role:** with E in place it only cross-checks. It can't separate same-size displays, which is why E is the real fix.

### Not solved

- **The login reallocation:** there's still a moment where the Metal bundle routes from its cached table before the kernel relearns a reused ID. The resets hide it. The clean fix is on the Metal side: forget an ID as soon as the bundle sees it re-identified, as the selector-24 note path you already have would allow.
- **A display that leaves and comes back:** it keeps its first place in our arrival order for the rest of the boot. We haven't handled real hot-plug departures yet.

Thanks again for the driver. Happy to run any build or log-only boot that helps.
