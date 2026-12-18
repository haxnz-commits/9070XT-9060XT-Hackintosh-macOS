# Video workstream: hardware video decode on the RX 9060 XT (Navi 44)

Goal: make HEVC (and ideally H.264/AV1/VP9) decode run on the card's VCN engine on the RX 9060 XT, so VideoToolbox stops
falling back to software (an aerial screensaver costs 6-12 CPU cores today), without disturbing the displays.

Base: branch `dp2-4k-cache` (our fork of ekremx25/9070XT-9060XT-Hackintosh-macOS v0.10.2 + local display patches).
Installed and running on the test Mac: Navi48Bringup 0.1.174, RDNA4FB 0.0.65, Navi48Metal 297, Navi48VADriver 0.5.14 (514).
Card: ASRock RX 9060 XT Steel Legend, device 0x7590 (gfx1200), subsystem 1849:5407. macOS 26.7.4 (25G429).

## What we observed (2026-12-18)

Hardware video is enabled by NVRAM `navi48-gva=1` (publishes IOGVACodec=AMDVCN2, IODVDBundleName=Navi48VADriver,
IOVARendererID + HEVC/VP9 capability dictionaries on Navi48Accelerator) and `navi48-vcnrt=2` (VCN runtime). RDNA4 Settings
"Step 7" also turns on gfxmax/gfxcg/idlex, but gva+vcnrt alone are enough to reproduce everything below.

1. With gva/vcnrt off: AppleGVAHEVCDecoder is not used; VTDecoderXPCService decodes in software (~600% CPU for the 4K aerial).
2. With gva=1 vcnrt=2:
   - Registry: `Navi48,GVA = "gva op=1 rc=0 present=0x7 latched=1"`; /var/log/navi48-gva.log: hevc10/vp9_10/enc published OK.
   - VTDecoderXPCService loads AppleGVAHEVCDecoder + Navi48VADriver.
   - `Navi48,VCNRuntime`: `VCNRT up seq=1 result=0(OK) powered=1 quarantine=0 reserved=1 ... DFS=19/19->19/a PLL=2d->2d
     ... lit=7->7 OTGdelta=6,6,6,0->6,7,6,0 ... ib_jobs=0 fences=0,0 ... decode_attempt=0 decode_retained=0` (see
     evidence-vcn-ioreg.txt). The engine is powered but has never run a single IB job.
   - `Navi48,VCN50 = "enabled: retained 160Hz owner; baseline-relative DML; reviewer card validation required"`.
   - `Navi48,VCNSessions = "1 of 8 live, 0 refused full: [0 hevc 3840x2160 p2 view o0019]"` (the aerial, HEVC Main10 4K).
   - `Navi48,VCNServiceLastReply = "VCN55 selector=43 rc=00000000 reason=0 flags=14487 session=48 (OK)"`.
   - VA bridge os_log (subsystem com.navi48.va), repeated for every later decoder:
     - `[native] open: accelerator service found rc=0x0, final rc=0x0`
     - `[native] service-disabled-or-quarantined rc=-1 reason=0 (none)`
     - `[native] probe rc=-1 reason=4294967295 (reply-unavailable)`
     - `[native] CREATE rc=-536870184 reason=4294967295 (reply-unavailable)`   (rc = 0xe00002d8)
     - `[avd] N48VA: CreateContexts: no kernel decode session available (rc -1): refusing (software decode)`
     - `[avd] N48VA: CreateContexts: the kernel decoder service has no room for a 3840x2160 HEVC 10-bit session now (rc -1)`
   - AppleGVA then logs `[HEVC] GVA ERROR: Couldn't set the stream resolution` and VideoToolbox falls back to software:
     the VTDecoderXPCService went to ~1250% CPU. A 1080p 8-bit HEVC test clip was refused the same way.
   - Side effect: with vcnrt=2 the second DisplayPort monitor (pipe 1, "MAG #2") flickers / shows other displays'
     surfaces. Note OTGdelta changes only for pipe 1 (6 -> 7) and DFS 19/19->19/a when VCN powers up.
   - WindowServer: `WSGVAInitialize_block_invoke: -1 0`.
3. The installer's own docs say Step 7 hardware video works on the RX 9070 XT (Navi 48). The README says RX 9060 XT
   acceleration "is being ported".

Driver log of the gva-on boot: n48-log-20261218-180244.txt (this folder). More logs on the Mac in /Library/Logs/RDNA4/.

## Layout

- Kernel VCN code: kernel/navi48-bringup/src/amd/vcn*.{cpp,h,inc}, vcn_decode*, vcn_discovery*, vcn_admission.h,
  kernel/navi48-bringup/src/Navi48GvaABI.h, firmware kernel/navi48-bringup/firmware/vcn_5_0_0.bin
- User-space VA bridge (Navi48VADriver.bundle): video/va-bridge (bridge.c, n48avd.c, native_iokit.c, avd_gate.c, ...)
- GVA registry publisher: services/navi48/gva (gva.py, gva-boot.py, *.plist, gvacaps)

## Agent notes

- kernel.md: kernel VCN path (why no job reaches the engine on Navi 44)
- bridge.md: VA bridge / quarantine / session handshake
- reference.md: upstream status + Linux amdgpu Navi 44 VCN differences + display-clock side effect

## Result 1 (2026-12-18 18:30): HEVC hardware decode WORKS with `navi48-vcnrt=1`

NVRAM `navi48-gva=1 navi48-vcnrt=1` (Step 4 otherwise; n44vcn/n44mem left at their defaults). `vcnrt=2` selects the VCN50
"retained 160Hz owner" path (Navi48Bringup.cpp:2250-2254), which is 9070 XT-specific and always fails on Navi 44;
`vcnrt=1` latches the classic runtime (n48vcnrt::latch(true)), the path upstream proved on Navi 44 in Nov 2026.
RDNA4 Settings "Step 7" writes vcnrt=2 on every card, so it is wrong for the RX 9060 XT.

Test: 1080p HEVC clip -> ProRes via avconvert: 4 s (was 13-17 s in software), VTDecoderXPCService ~7 % CPU, no GVA ERROR,
no bridge errors; decoded frame is clean (test1-decoded-frame.png).

Still open: with video on, the display pictures swap between monitors (MAG #2 / TV), the issue #5 surface-routing bug,
triggered when the VCN powers up. Also: the "VCNSessions" string is stale and the VCNRuntime counters are a power-up snapshot.

## Result 2 (2026-12-18 18:41): corrected "Step 7" is the daily config

NVRAM navi48-gfxmax=1 gfxcg=1 idlex=680 gva=1 vcnrt=1 plus nb/always-* flags (RDNA4 Settings Step 7, but vcnrt=1).
Boot verified; GfxClockGating applied; GfxClockPolicy "firmware (clock follows the load)" (the 200 MHz cap is gone);
IdleX applied 680; GVA present=0x7; VCNRT up. HEVC 1080p decode 4 s. Display guard (local/n48dispguard.sh) resets the
surface table on VCN power-up: ~5 s of screen swapping at login, then stable (user confirmed twice).
