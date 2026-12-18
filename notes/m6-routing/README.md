# M6 workstream: pictures routed to the wrong monitor (upstream issue #29 item 5)

Goal: every display always scans out its own picture on the RX 9060 XT Steel Legend with three displays, without the
`navi48-m6swap=1` workaround and without the display guard's surface-table resets (local/n48dispguard.sh).

Base: branch `m6-routing` (from `video-9060xt`, itself from `dp2-4k-cache`). Running on the test Mac: Navi48Bringup 0.1.174
(dp2-4k-cache build), RDNA4FB 0.0.65, Navi48Metal 297. Card 0x7590 (Navi 44), subsystem 1849:5407. macOS 26.7.4.

## Setup

- DP1 (PHY A) -> MSI MAG 274UPF E2 #1, 3840x2160@60, scaled "looks like" 3360x1890 (6720x3780 backing). Main display.
- DP2 (PHY B) -> MSI MAG 274UPF E2 #2, same model and size (our build gives it serial 0x80000001 so macOS extends).
- HDMI (PHY C) -> 1080p60 TV (third display, our `hdmi3c` path).
- NVRAM: navi48-m6swap=1 navi48-hdmi3c=1 navi48-nohdmi2=1 navi48-dp2idle=1 navi48-nativeboot=1 navi48-dp2boot=1, and now
  navi48-gva=1 navi48-vcnrt=1 (hardware video) + gfxmax/gfxcg/idlex.

## Symptoms

1. Without `navi48-m6swap=1`, MAG #2 shows the TV's picture or alternates between its own and the TV's (flicker, red/blue tint
   shifts because the TV picture has a different colour treatment). With m6swap it is right at boot.
2. Even with m6swap, the table sometimes goes wrong later: MAG #2 alternated between MAG #1's and the TV's wallpaper (each
   display has a different wallpaper). Seen while the aerial screensaver/lock screen ran, and on every boot with hardware video
   on when the VCN powers up (~5 s of swapping at login). `dispctl m6reset` (empties the table; it relearns) fixes it each time.
3. In the past macOS would hardware-mirror the layout; the guard un-mirrors and resets (`hwmirror 1` in dispctl).

## Evidence (logs in this folder)

- i29a-bootA-m6swap-on.txt / i29a-bootC-m6swap-off.txt: upstream trial build 0.10.3-i29a (kernel 0.1.183), which adds
  `m6 learn where` lines. Same pipe -> slot mapping in both boots:
  `slot 0 (DP) -> instance 0`; `slot 1 "monitor A / index 2" -> instance 1` (swap off) or instance 2 (swap on);
  `slot 2 "monitor B / index 1" -> instance 2` (swap off) or instance 1 (swap on). Hypothesis posted upstream: the slot ->
  instance step follows slot order instead of the framebuffer index (index 1 = DP2 instance 1, index 2 = HDMI instance 2).
  Both boots also show `surface N SEEN ON TWO PIPES -> AMBIGUOUS` for surfaces 2-7 shortly after learning.
- ours-step7-vcnrt1-current.txt: our current build, current boot (hardware video on).
- Upstream: the maintainer could not find the cause of #5 (comment on issue #29); i29a only added diagnostics.

## Code

- Kernel: kernel/navi48-bringup/src/amd/native_disp.cpp, amd/native_m6_pure.h, dcn/navi48_scanx_flow.h, Navi48UserClient.cpp,
  Navi48NativeABI.h, Navi48MetalNub.hpp (surface table "M6Surf", reset "Navi48M6Reset", m6swap).
- Metal driver (WindowServer side): metal/navi48metal/n48_m6route.h, n48_m6x.h, Navi48CoreDisplay.m, Navi48Core.m,
  Navi48CoreDevice.m, test-m6x.c.
- Framebuffer (RDNA4FB): framebuffer/ (framebuffer indexes, connector order, EDID/serial, mirroring).
- Our local tool: local/n48dispguard.sh; dispctl (m6reset / extend) is in /usr/local/navi48/local on the Mac.

## Agent notes

- kernel.md: kernel learner, slot/instance mapping, m6swap, ambiguity handling
- metal.md: Navi48Metal scanout routing (how a present is attributed to a pipe and a surface)
- framebuffer.md: RDNA4FB framebuffer index <-> connector <-> OTG instance, and what changes on VCN power-up / screensaver
