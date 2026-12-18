A short follow-up. This is all from my own card (RX 9060 XT Steel Legend: MSI MAG 274UPF on DP1 + DP2, 1080p TV on HDMI), so treat it as a best-effort data point, not a pull request. The full write-up with every commit is on my fork: [notes/issue29-update-code-changes.md](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/blob/m6-routing/notes/issue29-update-code-changes.md) (branches [`m6-routing`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/tree/m6-routing) and [`video-9060xt`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/tree/video-9060xt)).

**1. Hardware video on the 9060 XT: Step 7 needs `navi48-vcnrt=1`.** With `vcnrt=2`, the driver takes the VCN50 "retained 160Hz owner" path. The first CREATE fails (`0xe00002d8`) and the service quarantines. With `vcnrt=1` (the classic runtime your NAVI44_NOTES show working on 25 Nov), HEVC decodes on the card at ~7 % CPU. `installer/n48-settings.sh` still writes `2` for Step 7.

**2. Display routing (item 5): WindowServer hands out display pipes in the order displays become usable, not in port order.**
- **What the frames carry:** a submit transaction and its pipe hold no display identity. The only identity is the pipe (`txn+0x28`), and `+0x98` / `+0x284` on the pipe give its framebuffer and index.
- **Why mine cross:** my MSI on DP2 drops its link once while waking and relinks ~9.5 s later. The TV becomes usable first and gets pipe 1, while the driver assumes pipe *k* = port *k*. That's the constant crossing `m6swap` compensated for.
- **What fixed it on my card:** mapping `dm+0x88[k]` to the k-th display to become usable, i.e. announced and link live. Commit [`18eff03`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/commit/18eff03).
- **Plus resets:** table resets once the order is complete, after a VCN power change, and after login. Without them it never settled.
- **Result:** with all of that, my boot looks like a normal macOS boot. The resets are a workaround for the Metal bundle routing a reused surface ID from its cached table before the kernel relearns it. A Metal-side "forget this ID" would be the clean fix.
- **Hot-plug matters too:** a display that arrives late or is replugged changes the order, so a fixed pipe = port assumption can't hold in general.

Thanks again for the driver. Happy to run any build or log-only boot that helps.
