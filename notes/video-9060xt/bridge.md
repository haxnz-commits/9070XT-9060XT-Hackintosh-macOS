# VA bridge (Navi48VADriver.bundle) and its kernel handshake on the RX 9060 XT

Repo `video-9060xt` @ 91e2dbc. Paths below are relative to the repo root. Evidence: Mac unified log
(`/usr/bin/log show`, subsystem com.navi48.va + AppleGVA, boot of 18:02 and 17:39), the driver logs
n48-log-20261218-173928.txt / -180244.txt, and evidence-vcn-ioreg.txt.

## TL;DR

* **This is not a bridge bug and not a session leak.** The kernel's first and only real VCN attempt of the boot (the
  bridge's 4K HEVC probe CREATE) fails inside the kernel, and the kernel then **quarantines the VCN service for the rest
  of the boot** (`uncertain=true`, which nothing ever clears). Every later decoder sees the quarantine bit in STATUS and
  refuses, so VideoToolbox falls back to software. A 1080p stream fails the same way because the quarantine applies to
  everything.
* The "1 of 8 live" session is a **stale registry string**. The kernel rewrites `Navi48,VCNSessions` only on CREATE and
  DESTROY. When the owner closes, drain() marks the session not live, but the string is not rewritten.
* The bridge cannot see *why* CREATE failed. On an error IOReturn, MIG sends back no struct output, so the reply is
  always "reply-unavailable" (reason 0xffffffff). The bridge's diagnostic fallback reads the wrong IOService, so it
  logs nothing either.
* "selector 43" in the brief is **STATUS**, not CREATE (CREATE=40, DECODE=41, DESTROY=42, STATUS=43:
  kernel/navi48-bringup/src/amd/vcn_service_abi.h:23-26).
* Decoding needs a kernel fix: the VCN must come up on Navi 44. After power-up the snapshot already reads
  `status=deadbeef vcpu=deadbeef` (log line 2755). On the bridge side we can only make the failure cleaner and the
  logs more useful (see Proposal).

## 1. Call sequence AppleGVA -> bridge -> kernel, and which step prints each line

| # | Step | Code | Kernel call |
|---|------|------|-------------|
| 1 | AppleGVA reads `IOGVACodec`/`IODVDBundleName`/`IOVARendererID` on Navi48Accelerator, dlopens /Library/GPUBundles/Navi48VADriver.bundle | published by kernel action 112: kernel/navi48-bringup/src/Navi48BringupAccelExperiment.inc:27-50; ABI kernel/navi48-bringup/src/Navi48GvaABI.h:9-17; boot publisher services/navi48/gva/gva-boot.py:2-35 (hevc10.plist etc. through `gvacaps`) | none |
| 2 | `AVD_CreateAVDAccelerator` | video/va-bridge/src/n48gate.c:10-30 (installed build is `-DN48_DEFAULT_ON`: refuses only if /private/tmp/n48va-off exists, :14-16) -> `n48avd_publish` src/n48avd.c:1650 (function table :1631-1648, renderer 0x01020002, 7 functions) | none |
| 3 | `CreateDriver` | src/n48avd.c:335 | none |
| 4 | `CreateContexts` (AppleGVA "set the stream resolution") | src/n48avd.c:370. Range check :385-391; for a decoder: `n48_bridge_new` + `n48_bridge_connect` :417-419 | see 4a-4c |
| 4a | connect_service | src/bridge.c:1291 -> :451-471 -> `open_native_once` src/native_iokit.c:84-122: reads `Navi48,VCNService` on Navi48Bringup (:89-101), `IOServiceOpen(Navi48Accelerator, N48N_UC_TYPE)` (:106-115) | logs **`open: accelerator service found rc=0x0, final rc=0x0`** (:117) |
| 4b | Hello (sel 0, ABI 1) | src/bridge.c:454-462 | native client open (driver log "client opened: slot 15 ... session 25") |
| 4c | STATUS (sel 43, handle 0) | src/bridge.c:464-469 | kernel/navi48-bringup/src/Navi48NativeClient.cpp:224-248 -> serviceCall kernel/navi48-bringup/src/amd/vcn_service_runtime.inc:91-174 -> backend STATUS kernel/navi48-bringup/src/amd/vcn_service_backend.inc:697. If flags lack bit 1 or have bit 4: **`service-disabled-or-quarantined rc=-1 reason=0 (none)`** (bridge.c:467) |
| 4d | HEVC: needs `N48V_FLAG_HEVC` in the STATUS flags | src/n48avd.c:425 | none |
| 4e | **Probe CREATE** (sel 40) of the stream's own size, HEVC profile 2, max_dpb 6 | src/n48avd.c:431-439 -> `n48_bridge_probe` src/bridge.c:1078 -> `open_or_fail_session` :555 -> `create_session` :474-553 -> `service()` :363-404 | vcn_service_runtime.inc:123-130 powers the VCN up (Op::Up: SMU msg 0x2a, DFS 19->0a, PSP LOAD_IP_FW type 13, log 2750-2765) -> backend CREATE vcn_service_backend.inc:700-791 |
| 4f | CREATE fails | `service()` logs **`CREATE rc=-536870184 reason=4294967295 (reply-unavailable)`** (bridge.c:397); `n48_bridge_probe` logs **`probe rc=-1 reason=4294967295 (reply-unavailable)`** (bridge.c:1116, rc -1 = N48_ERROR because `is_resources_failure` is false, :154-157 and :557-563) | rc 0xe00002d8 = kIOReturnNotReady = every Code that is not Ok/Argument/Busy/Resources (vcn_service_runtime.inc:169-173) |
| 4g | CreateContexts refuses | **`the kernel decoder service has no room for a 3840x2160 HEVC 10-bit session now (rc -1)`** (n48avd.c:438), then **`no kernel decode session available (rc -1): refusing (software decode)`** (n48avd.c:442), returns 10 (:452) | bridge freed -> IOServiceClose -> "client closed (clientClose): slot 15 ... 0 BOs" |
| 5 | AppleGVA: **`[HEVC] GVA ERROR: Couldn't set the stream resolution`** | same millisecond as 4g (18:04:05.670 -> .671), then it disposes pools/accelerator and VideoToolbox uses software | none |
| 6 | Every later decoder | 4a, 4b, then 4c sees the quarantine bit -> `service-disabled-or-quarantined` -> `no kernel decode session` -> AppleGVA error. About 1 ms each. Driver log: sessions 26-30 open and close with 0 BOs | |

GetPixelBufferInfo/allocate_pixel (n48avd.c:537-595), schedule (n48avd.c:1461) -> `n48_bridge_decode_hevc`
(bridge.c:946, session at the first picture :976) -> DECODE 41 never run: CreateContexts already failed.

Order in the Mac log of the 18:02 boot (17:39 boot is identical):
```
18:04:03.165 [native] open: accelerator service found rc=0x0, final rc=0x0
18:04:05.670 [native] CREATE rc=-536870184 reason=4294967295 (reply-unavailable)     <- 2.5 s: VCN power-up + fw load
18:04:05.670 [native] probe rc=-1 reason=4294967295 (reply-unavailable)
18:04:05.670 [avd] ... has no room for a 3840x2160 HEVC 10-bit session now (rc -1)
18:04:05.670 [avd] ... no kernel decode session available (rc -1): refusing (software decode)
18:04:05.671 (AppleGVA) [HEVC] GVA ERROR: Couldn't set the stream resolution
18:04:05.736 [native] open ... / service-disabled-or-quarantined rc=-1 reason=0 (none) / no kernel decode session ...  (x N, all later)
```
So the brief's line order is wrong: the CREATE failure comes **first**. "service-disabled-or-quarantined" comes only
afterwards, because the failed CREATE caused the quarantine.

### Why it is "reply-unavailable"
`service()` accepts a reply only when `n == sizeof reply && version == 1` (bridge.c:376). When the kernel's external
method returns an error, `IOConnectCallMethod`'s MIG reply carries only the return code, so the struct output is not
copied and `why = UINT32_MAX` (bridge.c:386). The kernel fills `reply.reason` carefully (Navi48NativeClient.cpp:233-241,
vcn_service_runtime.inc:166), but userspace never sees it on failure. The fallback `diagnostic_native`
(native_iokit.c:181-195) reads `Navi48,VCNServiceLastReply` from `IOConnectGetService(c)`. The connection was opened on
**Navi48Accelerator** (native_iokit.c:109), but the kernel sets the property on the **Navi48Bringup** owner
(Navi48NativeClient.cpp:245). So the advisory line never appears, and the real CREATE reason is lost: the next STATUS
overwrites LastReply.

### Decoding the kernel's STATUS reply
`Navi48,VCNServiceLastReply = "VCN55 selector=43 rc=00000000 reason=0 flags=14487 session=48 (OK)"`. The format is `%x`
(Navi48NativeClient.cpp:243), so flags = **0x14487** = enabled(1) | powered(2) | **quarantine(4)** | HEVC(128) |
ENCODER(1024) | AV1(16384) | CAP_OUT_CONTRACT(65536) = `N48V_CAPS|7` (vcn_service_runtime.inc:166). This is exactly
what bridge.c:466 refuses.

## 2. What the bridge needs from the kernel, and what Navi 44 / 0.1.174 lacks

| Requirement | Where checked | State on this Mac |
|---|---|---|
| `Navi48,VCNService` = 1 on Navi48Bringup (or unreadable) | native_iokit.c:89-101; set at kernel/navi48-bringup/src/Navi48Bringup.cpp:2274 when vcnrt is enabled | 1 (OK) |
| Navi48Accelerator openable with type `N48N_UC_TYPE` 0x4E34384E by a sandboxed VTDecoderXPCService (allow-list, navi48-apps=1) | native_iokit.c:106-115 | OK ("open admitted ... allow-listed user application") |
| Hello returns 4 words, word0 = ABI 1 | bridge.c:454-462 | OK |
| STATUS: version 1, reason 0, flags bit0 set, bit2 clear | bridge.c:464-469 | **bit2 (quarantine) set after the first CREATE** |
| `N48V_FLAG_HEVC` (128) for HEVC, `N48V_FLAG_AV1` for AV1 | n48avd.c:425; bridge.c:1325 | OK |
| `N48V_CAP_OUT_CONTRACT` -> CREATE asks for `N48V_CREATE_F_SYS_OUT` | bridge.c:480-482 | advertised, OK |
| CREATE reply: handle, same w/h, enabled, not quarantined, pitch %256, chroma %4096, output_bytes bounds | bridge.c:505-513 | never reached |
| **Huge** (`N48V_FLAG_HUGE` + SMALL_OUTPUT_BO + SYSTEM_INPUT + SURFACE_ANY + SURFACE_CACHE + view) only when w > 4096 or h > 2304 | bridge.c:496-504, :535 | **not relevant**: 3840x2160 is not "over" |
| Output contract mask non-empty | bridge.c:536-549 | never reached |
| Busy (0xe00002d5) retried up to 2000 times with reason 0/9 | bridge.c:381-394, include/bridge.h:32-41 | not involved |
| Resources = rc 0xe00002be or reason 21 or 12 | bridge.c:154-157 | note: in the kernel enum, 12 is `Divider` and 21 is `Resources` (kernel/navi48-bringup/src/amd/vcn_runtime_pure.h:26-39). Harmless here |

**Nothing in the ABI is missing or different on Navi 44 / kernel 0.1.174.** All capability flags are advertised and
the bridge accepts them. The only thing missing is a VCN that survives its first session start.

Reason codes (vcn_runtime_pure.h:26-39): 0 Ok, 1 Disabled, 2 Argument, 3 Busy, 4 Device, 5 Discovery, 6 HighRate,
7 Round, 8 Held, 9 Owner, 10 Mailbox, 11 Transport, 12 Divider, 13 Frames, 14 Quarantined, 15 AlreadyUp, 16 NotUp,
17 ClosedPhase, 18 Timer, 19 Closing, 20 Tested, 21 Resources, 22 Firmware, 23 PspBusy, 24 PspUncertain,
25 RingFailed, 26 IbFailed, 27 StopFailed, 28 DecodeFailed, 29 WindowBeforePower. The bridge names only 0, 9 and
0xffffffff (bridge.c:350-357).

## 3. Why the first 4K session "exists" but nothing decodes, and why the later ones are refused

Kernel CREATE path (vcn_service_backend.inc:700-791):
1. `sessions.claim(owner,c)` (:704). From here on the slot is live, which is the "1 of 8 live ... hevc 3840x2160 p2 view".
2. sysOpen/allocate/budget pass. No "create refused" line in the driver log.
3. The ring is not running, so `prepare()` + `startDpgAndTest()` (:730-737), then zeroing of arenas, then the
   firmware session-create `job()` (:766).
4. Some step returns non-Ok. No "decoder job FAILED" line was logged (decReport, :264-272, prints only when a job
   reached its diagnostics), so the failure was most likely **before the job**: `prepare()` or the ring test
   (`RingFailed`, 25), which fits the `status=deadbeef vcpu=deadbeef` read right after power-up. Kernel-side
   confirmation belongs to kernel.md.
5. Not soft-recoverable: only `DecodeFailed` with a proven ring stop qualifies (:776-786). So
   `s->uncertain=true; uncertain=true;` (:788). `tableSay()` (:791) records the session as live, and
   `Navi48,VCNSessions` is published from that (Navi48NativeClient.cpp:246).
6. serviceCall sets `state.quarantined` from `faulted()` (vcn_service_runtime.inc:155) and returns
   kIOReturnNotReady (:173).
7. The bridge closes its connection. `drain()` (vcn_service_backend.inc:891-914) then does `s.live=false` but keeps
   the memory ("retain uncertain memory") because `uncertain` is set. `Navi48,VCNSessions` is not refreshed on close
   (only on CREATE/DESTROY), so it keeps saying "1 of 8 live".
8. `uncertain` is never reset: the only assignments are the initializer and `=true` (grep
   `uncertain=false` -> only :19). Every later CREATE/DECODE gets `Quarantined` (backend :698-699, runtime :120), and
   every STATUS carries flag 4. So the service is dead until reboot.

So: **it is not a bridge session leak.** The bridge had no handle: with no reply, `r.version==0`, so bridge.c:491
records nothing. A DESTROY would also have been answered `Quarantined` (backend :699 applies to every op except
STATUS). A bridge-side destroy-on-failure, a retry, or a 1080p fallback cannot help, because the quarantine is global
and sticky. Retrying would only add 2.5-s VCN power-up attempts, and the kernel refuses them anyway.

## 4. Version check

* Installed: /Library/GPUBundles/.Navi48VADriver.bundle.real/Contents/Info.plist = 0.5.14 / 514.
  `Navi48VADriver.bundle` is a symlink to the firmlinked copy in CoreTypes.bundle/Contents/Library/RDNA4.
* Source: the version is stamped only by the `n48rel` target (video/va-bridge/Makefile:112-120, sed 0.0.1 -> 0.5.14
  and 1 -> 514). src/Info.plist itself says 0.0.1/1. The bump from 0.5.13 to 0.5.14 is commit 7dad778 (15 Dec,
  "Identify local PR review builds"). The last code change is 2ba6b4d (portable NV12 row copy). So **the branch source
  is the installed 0.5.14** (assuming it was built from this tree; same version string, binary not compared).
* Upstream: `git log HEAD..upstream/main -- video/va-bridge` shows only 0fc9f74 (a test-timing fix in
  tests/vcn_contract_bridge_test.c). The ABI header, Navi48GvaABI.h and services/navi48/gva are unchanged upstream.
  Upstream kernel commits 0.1.175-0.1.181 and fdff577 ("Qualify HDMI pipe-1 for VCN video decode") change display-layout
  qualification for the VCN bracket, not the session/quarantine path. **No upstream bridge change addresses this.**

## 5. Proposal

### 5a. What makes decode work: kernel (not the bridge)
Bring VCN 5.0 up on Navi 44 so the first session start does not fail (see kernel.md: registers read deadbeef after
Op::Up; fw type 13 loads OK). Until then, no bridge change can produce hardware frames.

### 5b. Bridge-side changes for a clean failure and better evidence (small; build tests in tests/vcn_contract_bridge_test.c)
1. **Read the real reason** (most useful, about 3 lines): in `diagnostic_native` (native_iokit.c:184-185), read
   `Navi48,VCNServiceLastReply` from `IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("Navi48Bringup"))`
   instead of `IOConnectGetService(c)`. The failed CREATE then logs e.g. `reason=25 (RingFailed)`. (Sandbox: the 0.2.1
   note at native_iokit.c:94-97 says WebKit.GPU cannot read Navi48Bringup properties; VTDecoderXPCService evidently can,
   since it reads `Navi48,VCNService`.)
2. **Process-wide quarantine latch**: when STATUS shows flag 4 (bridge.c:466), set a static flag in native_iokit.c
   and refuse later `open_native` calls without IOServiceOpen. This saves the native-client open/Hello/close per decoder
   (the driver log shows 5+ extra native client opens per decoder burst, "27 extended opens"). It is safe because the
   kernel quarantine lasts until reboot. Leave it out if you want the bridge to recover by itself after a future kernel
   learns to clear quarantine.
3. Optional: give names to the kernel codes in `n48_reason_name` (bridge.c:350-357), and drop `12u` from
   `is_resources_failure` (bridge.c:156), which is `Divider` in the current enum.

Not proposed: destroy-on-failure, retry, or a 1080p path. They are useless while the quarantine is sticky (section 3).

### 5c. Registry / kernel side for a clean fallback
* The cheapest clean state today is what the Mac has now: `navi48-gva` off (no AppleGVA properties). AppleGVA then never
  loads the bundle, VideoToolbox goes straight to software, and with vcnrt off the pipe-1 flicker is gone too.
* Kernel (for kernel.md): refresh `Navi48,VCNSessions` after drain/close; when CREATE fails before any job ran (ring
  start), free the slot instead of keeping it uncertain, and/or let a STATUS reply say "permanently quarantined" so the
  bridge's latch has a defined signal. An automatic `gva op=2` (remove properties) when the VCN quarantines would make
  AppleGVA stop picking the hardware path for the rest of the boot.

### 5d. Build and test install (on the Mac, by the user; nothing was built or installed by me)
```
cd video/va-bridge
make test            # host tests (bridge contract, hevc8k, vp9 header)
make n48rel          # -> build/rel/Navi48VADriver.bundle (N48_DEFAULT_ON, 0.5.14/514, ad-hoc signed)
```
Bump the version in Makefile:116 (e.g. 0.5.15/515). gpubundle-links.sh compares CFBundleVersion and CDHash, so a new
CDHash is enough, but a distinct version makes the logs unambiguous.

Install with a rollback path:
```
sudo ditto /Library/GPUBundles/.Navi48VADriver.bundle.real ~/n48va-0.5.14-backup.bundle
sudo rm -rf /Library/GPUBundles/.Navi48VADriver.bundle.real
sudo ditto build/rel/Navi48VADriver.bundle /Library/GPUBundles/.Navi48VADriver.bundle.real
sudo chown -R root:wheel /Library/GPUBundles/.Navi48VADriver.bundle.real
sudo /usr/local/navi48/nb/gpubundle-links.sh   # sees "link to it, other code" -> remakes the RDNA4 hard-link copy, relinks
tail -2 /var/log/navi48-nbguard.log            # expect "Video driver link: ... (515), made again"
```
Rollback: the same steps with the backup bundle. Quick kill switch without reinstalling: `touch /private/tmp/n48va-off`
(n48gate.c:16; AVD_CreateAVDAccelerator then refuses at once). VTDecoderXPCService must restart to load the new code
(close the video app, or wait for the XPC service to exit).

## Confidence and open questions

* High: the line-to-code mapping, the STATUS flags decode (0x14487 has the quarantine bit), that the quarantine is
  sticky for the boot, that the "1 of 8 live" string is stale, that MIG drops the reply, and the wrong-service
  diagnostic.
* Medium: that the CREATE failure was `RingFailed`/`prepare` rather than `DecodeFailed` (inferred from the missing
  decReport line and the deadbeef registers). Fix 5b.1 would turn this into a fact on the next gva-on boot. Also
  `ioreg -l -w0 | grep VCNRuntimeHistory` right after the failure may show a second history entry with ring_error.
* Not checked: whether the installed binary is byte-identical to a build of this tree (the version matches; no
  `codesign -d`/hash comparison was run on the Mac). Not checked: AppleGVA's exact call order between CreateDriver and
  CreateContexts (pool calls). The timestamps only pin CreateContexts as the failing call.
* Open: why VTDecoderXPCService reached ~1250 % CPU with gva on, versus ~600 % off. Every bridge refusal after the first
  takes ~1 ms, so it is probably AppleGVA/VT re-creating decoders repeatedly (the screensaver opens several), not the
  bridge's cost.
