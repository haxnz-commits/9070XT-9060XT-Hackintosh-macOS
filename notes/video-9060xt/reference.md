# Reference: upstream status, Linux amdgpu, display-clock side effect (RX 9060 XT video)

Researched 2026-12-18. Upstream = `upstream/main` @ 270a189 (0.10.3, 17 Dec). Our base `dp2-4k-cache` forks from 404f57e
(0.10.2). Linux sources = torvalds/linux master (v7.4-rc7). Mesa = main.

## TL;DR

- The VCN 5.0.0 hardware path is NOT the problem. It is the same IP, same firmware, one instance on both dies, and upstream has
  already decoded on a Navi 44 (25 Nov, kernel 0.1.9; 3 Dec, 4K60 AV1 at 75 Hz). On our boot the engine also powered up OK.
- What fails is the **admission policy behind `navi48-vcnrt=2`**. Since VCN50 (Dec), mode 2 means "retained 160Hz owner": the
  RX 9070 XT reference machine's 160 Hz bracket (vcn50/55/56/57/60). Its constants are Navi 48 clocks and Navi 48 layouts.
  Our card fails two of its checks: the DPP DID, and a three-display layout.
- Pipe 1 flicker: the clock step on VCN power-up (DCFCLK 720 -> 1800 MHz) has already run on a Navi 44 with no flicker. The
  "OTGdelta 6 -> 7" is a counting artefact. The symptom ("pipe 1 shows other displays' surfaces") matches the known M6
  instance-routing bug (#15, #29 item 5), not a clock problem.

## 1. Upstream status

- Card table in README (75241a3, 17 Dec): the RX 9060 XT row says "testers have run ... hardware video ... on specific boards".
  The word "Experimental" was removed.
- `docs/NAVI44_NOTES.md` (upstream/main) is the main source:
  - **25 Nov ~03:40**: "hardware video on Navi 44: NOT a switch". The VCN power window was admitted only in the reference
    machine's display states: (a) the plain path `vcn_runtime_pure.h displayReason()` (main display 59..61 Hz, DCF DID == 25),
    or (b) vcn50/55/60 (live 160 Hz DP, layouts Hdmi165 / Pipe1Dp165 / OneDisplay, DID 0x18 -> 0xa, 750 -> 1800 MHz).
  - **25 Nov ~08:50**: "HARDWARE VIDEO WORKS on Navi 44, first try". This was rc4r, kernel 0.1.9, Step 7 = gva=1 + vcnrt=2,
    one 2560x1440@60 foreign main display. `VCNRT up ... activity=4 DFS=19/19->19/a ... lit=1->1 OTGdelta=6->6`; 16 sessions OK.
    "on Navi 44 the PSP load of vcn_5_0_0, the ring and the decode service all work unchanged". It also says
    "vcn_5_0_0.bin is shared by both chips".
  - **3 Dec (0.1.94-0.1.105)**: at 75 Hz PowerUpVcn got no answer. The cause was UCLK p-state: the vblank is 369 us and the
    watermark is 404 us. The fix is NVRAM `navi48-n44vcn` (force DCHUBBUB_ARB_DRAM_STATE_CNTL p-state "allow", together with
    the UCLK floor). It became automatic in 0.1.105 (`Navi48,N44VcnPstate`). Navi 44 also defaults to a 600 MHz DISPCLK/DPPCLK
    floor through the DAL mailbox (`navi48-n44disp`, absent = 3).
  - "A card with a foreign main display, which is every RX 9060 XT, uses the plain path (`amd/vcn_runtime_dcn.inc`)". This
    assumption breaks on our board: the main display is the qualified 3840x2160 monitor
    (log: `native-boot: the display the firmware lit is qualified`), so `activity=0`.
- The VCN50 mode-2 latch (`Navi48Bringup.cpp:2250`, ours) sets
  `"Navi48,VCN50" = "enabled: retained 160Hz owner; baseline-relative DML; reviewer card validation required"`. That string
  appears exactly in our ioreg. The VCN55 qualified layouts (`vcn55_pure.h`) are `Hdmi165, Pipe1Dp165, OneDisplay`, plus
  `Pipe1Hdmi` in upstream fdff577 (16 Dec, not in our base). There is no three-display layout, so a three-display layout is
  `Unknown` and not qualified.
- CHANGELOG 0.10.3: "The video path had been confirmed on the developer's RX 9070 XT with both displays attached". Video with
  three displays, or VCN55 on any 9060 XT, is not recorded as validated anywhere. The 0.10.0 and 0.1.169/171 entries list
  "Not run: ... an RX 9060 XT".
- GitHub (read-only): there are no issues about 9060 video, VCN, gva or HEVC. Discussions are disabled. Related issues:
  - [#29](https://github.com/ekremx25/9070XT-9060XT-Hackintosh-macOS/issues/29) (our own Steel Legend 3-display report). Item 5:
    M6 learns DP2's surfaces on the HDMI instance and the other way round. `navi48-m6swap` is a workaround; the root cause is
    open.
  - [#15](https://github.com/ekremx25/9070XT-9060XT-Hackintosh-macOS/issues/15): a 9060 XT second display "alternates between
    two complete pictures". The maintainer called it "a routing bug" in the M6 flip.
  - [#30](https://github.com/ekremx25/9070XT-9060XT-Hackintosh-macOS/issues/30): a 9060 XT with an HDMI main display.
- Upstream since our base, relevant to video: fdff577 "Qualify HDMI pipe-1 for VCN video decode" (adds `Pipe1Hdmi`) and
  f696cfb 0.10.3. Neither adds a 3-display or a Navi 44 clock case.

## 2. Linux amdgpu: VCN 5.0.0 on Navi 44 vs Navi 48

| Item | Navi 44 (GC 12.0.0) | Navi 48 (GC 12.0.1) | Source |
|---|---|---|---|
| VCN IP | 5.0.0 | 5.0.0 | [soc24.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/amdgpu/soc24.c) `soc24_query_video_codecs` |
| VCN instances | 1 | 1 | [AMF HW table](https://github.com/GPUOpen-LibrariesAndSDKs/AMF/wiki/GPU-and-APU-HW-Features-and-Support) ("RX 906x / Navi44 / VCN 5.0 / 1", same for Navi48); our log `inst=0 bases=7800/7e00` |
| pg_flags | VCN, JPEG, VCN_DPG | VCN, JPEG, **JPEG_DPG**, VCN_DPG | soc24.c `soc24_common_early_init` |
| external_rev_id | rev + 0x40 | rev + 0x50 | soc24.c |
| Codec caps | identical: H.264 4096² L5.2, HEVC 8192x4352 L6.2 (186), VP9/AV1 8192x4352, JPEG 16384² | same | soc24.c `vcn_5_0_0_video_codecs_decode_array_vcn0` |
| Firmware | `amdgpu/vcn_5_0_0.bin` (one file per IP version, no per-ASIC copy) | same | [amdgpu_vcn.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/amdgpu/amdgpu_vcn.c) (fw name built from the UVD IP version) |
| Power | `PPSMC_MSG_PowerUpVcn` param `inst<<16` (dGPU); harvested instances skipped | same | [smu_v14_0.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/pm/swsmu/smu14/smu_v14_0.c) `smu_v14_0_set_vcn_enable`; [smu_v14_0_2_ppt.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/pm/swsmu/smu14/smu_v14_0_2_ppt.c) MSG_MAP PowerUpVcn/PowerUpJpeg (one ppt file for 14.0.2 and 14.0.3) |

- [vcn_v5_0_0.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/amdgpu/vcn_v5_0_0.c) has no ASIC switch.
  The same code runs on both dies:
  - unified queue (`AMDGPU_FW_SHARED_FLAG_0_UNIFIED_QUEUE`, `sq.is_enabled=1`);
  - doorbell `(vcn_ring0_1 << 1) + 2 + 8*i`;
  - `AMDGPU_VCN_SMU_DPM_INTERFACE_FLAG` (dGPU type);
  - DPG mode when `AMD_PG_SUPPORT_VCN_DPG` is set, which is true on both.
  The only Navi 44 difference is that JPEG is not in DPG mode (it matters only if JPEG is used).
- Harvesting: [amdgpu_discovery.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/amdgpu/amdgpu_discovery.c)
  reads `harvest_config` from the IP discovery per-IP harvest bit, or the harvest table
  (`amdgpu_discovery_read_harvest_bit_per_ip` / `_read_from_harvest_table`). It has no Navi 44 quirk. The quirk
  (`amdgpu_discovery_harvest_config_quirk`) is for older Navi parts. Our log already reads discovery (`discovery=1050000`).
- Conclusion: Linux treats the VCN on the two dies identically. Upstream's 9060 tester run confirms this on macOS.

## 3. Display-clock interaction

- On Linux, VCN power-up never touches DC. `dpm_set_vcn_enable` only sends PowerUpVcn to the PMFW. DC sets **hard minimums**
  through [dcn401_clk_mgr.c](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/amd/display/dc/clk_mgr/dcn401/dcn401_clk_mgr.c)
  (DCFCLK is read from DFS slice 3, `CLK0_CLK3_DFS_CNTL`). The PMFW may run a clock above the hard minimum, and DML is
  computed for the minimums, so a higher DCFCLK is safe. DC does not recompute bandwidth when VCN powers up.
- What can glitch displays is **UCLK (memory clock) switching**. The PMFW switches UCLK only when DCN signals p-state "allow"
  inside a blank long enough for the watermark. VCN load raises the UCLK demand. Upstream's 75 Hz finding is exactly this.
  Our boot holds the UCLK floor (log 368: `SetUclkPstateAllow 0 ... UCLK floor 1258 MHz`), so on this boot no UCLK switch
  should happen during the VCN window.
- How to read our line `DFS=19/19->19/a`: the DCF DID goes 0x19 -> 0x0a, which at VCO 4500 MHz is 720 -> 1800 MHz. This is the
  PMFW raising DCFCLK on PowerUpVcn. The 9060 tester's working, flicker-free single-display run shows the same step.
- How to read `OTGdelta 6,6,6 -> 6,7,6`: the 101 ms sample at 60 Hz holds 6.06 frames, so a count of 6 or 7 depends only on
  phase. The log's `measured_mHz=69245` for OTG1 comes from that one frame and does not show pipe 1 retiming.
- The likelier cause of the flicker: "shows other displays' surfaces" is the M6 instance-mapping bug (#15, #29 item 5).
  Two candidate triggers:
  - The vcn55 pipe-1 bracket reads and holds Navi 48 pipe-1 registers. It reads `gDcn.seg[1]` DTO words and `seg[2]+0x1c05`
    VSTARTUP (`vcn55_dcn.inc`), assuming 9070 instance numbering. On the Steel Legend, instances 1 and 2 are swapped
    (m6swap).
  - The VCN path allocates a 174 MiB GART "surface arena" right after power-up (log 2760), which could disturb M6
    learn/retire.
  Both are hypotheses for kernel.md to check.

## 4. Mesa / VA-API (RDNA4)

[ac_vcn_dec.c](https://gitlab.freedesktop.org/mesa/mesa/-/blob/main/src/amd/common/ac_vcn_dec.c) never tells gfx1200 from
gfx1201. Everything is keyed on `VCN_5_0_0` / `GFX12`:

- `addr_mode = RDECODE_ARRAY_MODE_ADDRLIB_SEL_GFX11`, AV1 v2;
- DPB alignment 64 for all codecs;
- tier-0 `db_swizzle_mode = RDECODE_VCN5_256B_D`;
- GFX12 output swizzles `ADDR3_*_2D` -> `RDECODE_TILE_8X8`;
- tier 3 when the bit depth is not 12;
- JPEG v3.

The only per-die risk is tiled output whose layout depends on `GB_ADDR_CONFIG` (pipes/banks; Navi 44 has a 128-bit bus).
P010 linear output is unaffected. This would matter only after admission is fixed, and only if the bridge uses tiled surfaces.

## Ranked reasons the Navi 48 path fails as-is on Navi 44 (this board)

1. **The mode-2 bracket requires Navi 48 display clocks.** `vcn55_dcn.inc:245`:
   `did = n48vcn55::dppDidOk(raw)`, where `raw = kRegDfs1`. It accepts DID 24/25 only (22/23 in tier 2), i.e. 750/720 MHz.
   Navi 44 sets a 600 MHz DISPCLK/DPPCLK floor by default, which reads back as DID **0x1d** (log 369: `DPPCLK 620689 kHz
   (0x1d)`; DENTIST `0x1d191d1d`). The check therefore always fails: capture step 101, the bracket is never "held", and
   `n48vcn50::requested()` makes the service answer Quarantined/NotReady. That matches the bridge's
   `service-disabled-or-quarantined` / `reply-unavailable`. `n48vcn56::steadyDid` (24/25) and the 720/750/1800 MHz constants
   carry the same Navi 48 assumption.
2. **No qualified three-display layout.** `lit=7`. `vcn55_pure.h layout()` knows only Hdmi165 / Pipe1Dp165 / OneDisplay
   (+ Pipe1Hdmi upstream). With three displays it returns Unknown, which is not `qualified`. The 9070 path was never validated
   with three displays either.
3. **Mode 2 was repurposed after the 9060 run that worked.** In Nov, Step 7 (`vcnrt=2`) ran the plain path. Since VCN50 it is
   the 9070 "retained 160Hz owner" bracket ("reviewer card validation required"). Step 7 still writes `vcnrt=2` on a 9060 XT.
   The plain path (`vcnrt=1`, `vcn_runtime_pure.h execute`) is the one proven on Navi 44. Its checks are main 59..61 Hz or
   foreign, `dfsD == 25` before, and lit set unchanged; our snapshot passes all of them (`dfsD` 0x19, 60 Hz, lit 7->7).
4. **Pipe-1 handling assumes the 9070's instance map.** This is a likely cause of the flicker, not a decode blocker (see §3).
5. **Low:** the 256 MiB BAR rule (CHANGELOG: an RX 9060 XT tester fell back to software with ResizeAppleGpuBars=0), and Mesa
   tiled-layout differences after admission. Hardware, firmware, ring and doorbell differences: none (see §2).

### What a port needs

- Make the bracket's clock constants per-die. On 1002:7590, accept the Navi 44 steady DPP/DCF DIDs (0x1d DPP with the
  n44disp floor, 0x19 DCF) or derive them from the boot snapshot. Do not hard-code 24/25.
- Give 1002:7590 a layout policy:
  - simplest: route 1002:7590 to the plain runtime path (mode 1 semantics), which upstream proved on Navi 44, keeping the
    automatic `n44vcn` p-state guard and the UCLK floor;
  - or add a `ThreeDisplay` layout whose admission is "lit set unchanged plus frames counting on every OTG".
- Do not let the vcn55 pipe-1 capture or mutators touch pipe 1 on Navi 44 until the M6 instance mapping (#29 item 5) is fixed.
  Map pipe -> OTG instance from the route table, not 9070 constants.
- Verify on the card: `Navi48,N44VcnPstate`, the VCN55 capture step (expect 101 today), and the frame counters on all three
  OTGs over a longer window (at least 1 s) before and after power-up.
