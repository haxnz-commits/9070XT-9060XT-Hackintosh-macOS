# RX 9060 XT (ASRock Steel Legend): 2 × DisplayPort + HDMI, all three at once

Notes for an upstream implementation. The working code is on
[haxnz-commits/9070XT-9060XT-Hackintosh-macOS, branch `dp2-4k-cache`](https://github.com/haxnz-commits/9070XT-9060XT-Hackintosh-macOS/compare/v0.10.2...dp2-4k-cache),
which is 10 commits on top of v0.10.2. It's written as local patches behind NVRAM switches, not as a clean feature. Take what's useful.

## Summary: what was fixed, and whether it's useful to you

| # | Problem | Who else hits it | What it is | Suggested upstream action |
|---|---|---|---|---|
| 1 | A second DP monitor that is asleep at boot never comes up. MSI monitors ACK native AUX writes with an extra length byte, and `dcn41_aux1.c` calls that an error, so training (which wakes the monitor) never runs | Anyone with an MSI (Novatek scaler) monitor on DP2 | **General bug** | Accept any native write ACK. A small change in `dcn41_aux1.c` |
| 2 | The HDMI port can't be a third display on this card. The third-display route is hard-coded to the 9070's PHY D, and the 9060 XT's HDMI is on PHY C | Every RX 9060 XT with 2 DP + HDMI | **Board data** | A compatibility-table entry (PHY C route plus its 3 DMUB templates) chosen by device/subsystem ID instead of my `navi48-hdmi3c` switch |
| 3 | DP2 comes up at 1080p instead of 4K. A monitor asleep at boot shows a generic 1080p stand-in EDID | Any second monitor that dozes at boot | **General improvement** | Optional: cache the last real EDID (I used NVRAM) |
| 4 | Two identical monitors get mirrored. Their EDIDs are byte-identical (same serial), so macOS mixes them up | Anyone with two monitors of the same model | **General bug** | Make the second display's serial distinct before publishing its EDID |
| 5 | The second DP monitor stays on the boot picture. In this layout the M6 surface table learns DP2's surfaces on the HDMI instance and vice versa, so the HDMI pipe gets downscaled 4K frames and pipe 1 gets none (`inst_geom_mismatch`) | Probably any layout where instance 1 isn't the 9070's | **Bug: root cause not found** | Worth a look in the pipe → instance mapping. My `navi48-m6swap` switch is only a workaround |
| 6 | Surfaces learned while macOS hardware-mirrored stay on the wrong pipes | Anyone who mirrors and then un-mirrors | **General bug** | Empty the M6 table when the mirror state changes (I added a user-client trigger) |
| 7 | A "Hardware Mirror" display freezes | Anyone whose macOS defaults to mirroring | **General** | Have RDNA4FB refuse `kIOMirrorAttribute` so macOS mirrors in software |

The most broadly useful are **1** (a one-line fix that brings up sleeping MSI monitors), **2** (a table entry for 9060 XT boards) and **5** (a mapping bug that only shows when the two outputs have different sizes). The rest are smaller.

The details and evidence for each are below.

## Hardware

| | |
|---|---|
| Card | ASRock RX 9060 XT 16 GB Steel Legend, `1002:7590` rev `C0`, subsystem `1849:5407` |
| Connectors | 0 = DP, PHY A, AUX0, HPD pin 1 · 1 = DP, PHY B, AUX1, HPD pin 2 · 2 = HDMI, PHY C, DDC2, HPD pin 3 (`gPortsIrregular` not set) |
| Monitors | 2 × MSI MAG 274UPF E2 (4K, identical EDIDs, serial 1) on DP, a 1080p TV on HDMI |
| Host | Z590, i7-11700K, macOS 26.7.4, OpenCore 1.0.5, VT-d on + `DisableIoMapper=true` |

Result: MAG #1 4K on pipe 0, MAG #2 4K on pipe 1 (the DP2 code), TV 1080p on pipe 2, extended, accelerated. Verified over several cold boots.

## Changes, by commit

1. **`e7e2af1`, a second DP monitor that is asleep at boot.** When the BIOS lights only DP1, the MSI on DP2 is in standby at boot.
   - **The root cause:** the MSI ACKs native AUX writes with an extra length byte (status count 2). `dcn41_aux1.c` treated that as an error, so sink setup failed and training never ran. Training is what wakes the monitor.
   - **Fixes:**
     - Accept any native write ACK.
     - Retry DPCD reads as 1-byte transfers after a timeout.
     - Make sink setup tolerant: log, then train anyway.
     - If the DP2 link fails, fall back to the idle slot instead of aborting the native boot.
     - Seed the EDID from RDNA4FB's copy.
   - **Switches:**
     - `navi48-nohdmi2=1`: HDMI is never used for slot 2.
     - `navi48-dp2idle`: rule v9 parks the idle slot only when a second DP sink is plugged.
2. **`408d45b`, HDMI on PHY C as the third display (instance 2).** The existing third-display path is the 9070 layout (MONB = OTG2 → DIG3 → UNIPHY D). For this board:
   - **New descriptor row:** MONB on PHY C (OTG2 / DIG2 / PHYPLL2 / SYMCLKC, `LINK_UNIPHY_C`), selected by `n48d2_monb_on_c`.
   - **Three DMUB templates:**
     - `pclk-otg2c-on {HDR_PCLK, 0x0016A8C8, 0x00022016, 0x2}`
     - `phyc2-enable-dvi {HDR_XMIT, 0x04020102, 0x3A02, 0x000C0003}`
     - `digc2-setup-dvi {HDR_DIGENC, 0x04020F02, 0x3A02, 0}`
   - **Supporting changes:**
     - The register guard admits DIG2 for MONB, and refuses SYMCLKD, when the flag is set.
     - A `seq3c` step list.
     - The display nub reads that display's EDID on DDC line 2.
   - **Opt-in:** `navi48-hdmi3c=1`. It runs only when the HDMI connector is plugged and has an EDID.
3. **`5465f5e` + `76885d4`, DP2 at 4K instead of 1080p.**
   - **The problem:** in standby the MSI's scaler presents a generic Novatek EDID (vendor `3a d4`, 1080p preferred), and only shows its own EDID once training wakes it. So the slot was built at 1080p.
   - **The fix:** the hot-plug watcher thread stores the last real DP2 EDID in NVRAM `navi48-dp2edid`, only when it changes, and it replaces the stand-in at the next boot. `fbpublish` accepts RDNA4FB's stand-in copy differing from the link's EDID.
   - **Avoid:** re-upping the link at boot to get 4K panicked (memory corruption and spinlock). So did busy-wait AUX retry loops.
4. **`3be7071` + `434a504`, a distinct serial for DP2.** Two identical monitors give byte-identical EDIDs (vendor, product and serial 1). When DP2's block 0 (bytes 0..125) equals AUX0's, the top byte of the serial is flipped and the checksum fixed. After that, macOS keeps an extended layout for this set instead of falling back to hardware mirroring.
5. **`6a352df`, RDNA4FB.** `kIOMirrorDefaultAttribute` answers 0 and `kIOMirrorAttribute` is unsupported. The pipes can't scan one another's plane, so a "Hardware Mirror" display froze on its last image.
6. **`cdfa138`, a `Navi48M6Reset` user-client property.** Setting it empties the M6 surface table at the next 1 s flush. Surfaces learned while macOS was hardware-mirrored stay on the wrong pipes, and the stale rule never frees them.
7. **`dca769d`, `navi48-m6swap=1`. This is the one that needs your eyes.**
   - **What happens:** in this layout the M6 surface table learns the second DP monitor's surfaces on instance 2 (the HDMI monitor) and the HDMI monitor's surfaces on instance 1. Evidence:
     - The bundle downscales 3840×2160 surfaces into instance 2's 1080p slots (`scaled copy … -> instance 2`).
     - Instance 1 gets only 1080p surfaces, and the size gate rejects every one (`inst_geom_mismatch` climbing about 44 per second).
     - So the DP2 monitor stays on the boot picture.
   - **The workaround:** the switch swaps MonA/MonB in `m6_learn` only. Both pipes then present at about 50 per second with 0 rejected.
   - **Not found:** why it happens. `framebufferOf(index)`, `fbpublish` (instance 1 → index 2, instance 2 → index 1) and the registry all look consistent, so the swap seems to be between the pipe's framebuffer (`pipe+0x98`) and the instance mapping for this layout. At 1080p on both, the swap is invisible (the two displays probably show each other's desktop).

## Outside the driver (not in the branch)

- **The Aquantia AQC107 (onboard 10GbE)** caused page-table corruption panics in `rx_pkt_queue` with `DisableIoMapper=true`. It's blocked on that EFI with OpenCore `Kernel > Block`, `Exclude`.
- **A small LaunchDaemon guard** watches for hardware mirroring, un-mirrors with CoreGraphics, then sets `Navi48M6Reset`. With commits 4 to 7 in place it hasn't been needed so far.

## Switches used

`navi48-n44=17 navi48-nativeboot=1 navi48-dp2boot=1 navi48-dp2idle=1 navi48-nohdmi2=1 navi48-nohdmic=0 navi48-hdmi3c=1 navi48-m6swap=1`, plus the flag file `/usr/local/navi48/nb/always-dp2`.

## Not tested

Sleep and wake, HDMI hot-plug at runtime, and the 9070 XT (every change is gated on the switches or the PHY C route).
