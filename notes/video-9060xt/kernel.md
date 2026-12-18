# Kernel side: why no VCN job runs on the RX 9060 XT (Navi 44)

Branch `video-9060xt`, kernel source `kernel/navi48-bringup/src`. All paths below are relative to that directory unless noted.
Evidence: `n48-log-20261218-180244.txt` (this folder) and the earlier boot `/Library/Logs/RDNA4/n48-log-20261218-173928.txt`
on the Mac (read-only grep). Both boots show the same sequence.

## TL;DR

- The VCN **powers up** (PPSMC PowerUpVcn answered), the **VCN firmware loads** through PSP (LOAD_IP_FW type 13, then the DPG
  register table, type 49), and then the **ring start fails silently** inside the first CREATE. The backend marks itself
  `uncertain` and the service stays quarantined until reboot. No CREATE message, IB or fence is ever submitted.
- The brief's counters (`ib_jobs=0 fences=0 decode_attempt=0`) come from the **power-up report**. That report is written
  before any CREATE and only holds counters for the old test ops. They say nothing about the service path.
- The best-supported cause: the **memory p-state "allowed" signal with three unsynchronised displays**. On this card PowerUpVcn
  took **1.45 s / 1.47 s** (logs 2754 / 2798). On a tester's 60 Hz single display it answered at once. This matches the
  tester's 75 Hz failure, where `navi48-n44vcn=1` gave "PowerUpVcn answered, session quarantined afterwards" and **`=3` made
  decode work** (docs/NAVI44_NOTES.md:232-244). The automatic guard (`n44vcn` absent) checks each pipe's blank on its own. It
  never sees that three free-running 60 Hz pipes rarely share a blank, so it forced nothing here (the log has no
  "VCNRT p-state" line, and `NAVI44_NOTES.md:255` puts a 60 Hz blank above the watermark).
- **Try this first, with no code change:** `sudo nvram navi48-n44vcn=3` (plus gva=1 vcnrt=2), then reboot. If that works, the
  minimal patch makes the auto guard treat two or more lit pipes as "short blank" (see the patch section).
- Hardware video already worked on Navi 44 for testers with one display (docs/NAVI44_NOTES.md:199-207, kernel 0.1.9; and
  :232-238, 4K60 AV1 at 75 Hz with n44vcn=3). No "Navi 44 unsupported" gate exists in the VCN code.

## 1. Path from CREATE to the ring, and where it stops

Correction to the brief: **selector 43 is STATUS, not CREATE.** `N48V_CREATE 40, DECODE 41, DESTROY 42, STATUS 43`
(amd/vcn_service_abi.h:23-26). `VCNServiceLastReply "VCN55 selector=43 rc=0 ... flags=14487"` is a STATUS reply. The flags are
printed in hex: 0x14487 = N48V_CAPS (0x14480) | enabled 1 | powered 2 | **quarantine 4** (format at Navi48NativeClient.cpp:242-245,
flag bits at vcn_service_abi.h:114). So the service was already quarantined when that STATUS ran.

Call chain:
1. `IOAccelNavi48NativeClient::externalMethod`, Navi48NativeClient.cpp:225-247. In mode 2 (`navi48-vcnrt=2`) it sets
   `reply.reason=UINT32_MAX`, calls `n48vcn48::native()`, and publishes `VCNServiceLastReply` and `VCNSessions`.
2. `n48vcn48::native()`, amd/vcn_service_native.inc:216. It takes the session lock, checks the BOs and wires the output surface,
   then calls `request()`, which goes to `n48vcnrt::serviceCall()` (amd/vcn_runtime.cpp:378-380).
3. `serviceCall()`, amd/vcn_service_runtime.inc:91-174:
   - line 120: `state.quarantined && op!=STATUS` returns `Code::Quarantined`, which line 173 turns into **kIOReturnNotReady =
     0xe00002d8**. This is the rc in the bridge log for every later decoder.
   - line 121: an 8-slot limit (`kDecodeSlots = N48V_MAX_SESSIONS = 8`, vcn_service_pure.h:16).
   - lines 123-130: a CREATE while unpowered runs `run(...Op::Up)`. That goes through `run50()` (vcn50_runtime.inc:97-101), which
     returns false here because no 160 Hz bracket candidate exists on this card, then to the base path `executePower48 -> execute()`
     (vcn_admission.h:8-13, vcn_runtime_pure.h:134-166). That produces `Env::send -> vcnrtPstateBegin + vcnrtSend`
     (vcn_runtime.cpp:179, vcn_runtime_smu.inc:5-57) and the log line `VCNRT up seq=1 result=0(OK)` (log 2759). The ib/fence
     counters in that line come from `format45`/`format46` test-op fields and were never touched.
   - line 151: `n48vcn48::backend()`.
4. `backend()` CREATE branch, amd/vcn_service_backend.inc:695-797:
   - 700-735: layout, budget, slot claim (`sessions.claim`), sysOpen, arenaReserve. Log 2760: "surface arena: 174 MiB", so
     execution got this far. Then allocate and `resources()`.
   - 736: `n48psp::acquire`.
   - 737-745: `prepare()` (vcn_runtime45.cpp:102-165) loads **fw type 13** (log 2762-2763, OK, tmr 0x83f7e00000). Then
     `n48vcn::startDpgAndTest()` (vcn_ring.cpp:283-435). Its `start()` lambda (309-343) does the power-status writes, then
     `sramApply = table()` (vcn_runtime45.cpp:93-99), which loads **fw type 49 = the DPG register table** (log 2764-2765, OK,
     184 bytes = 23 register pairs, matching `dpgTable`, vcn_ring.cpp:227-256). It then programs the ring and runs the
     END-packet ring test: RPTR must move within 500 ms (vcn_ring.cpp:337-342).
   - **This is where it stops.** No later vcnrt line exists. A failed `job()` always logs "decoder job FAILED" through `decReport()`
     (vcn_service_backend.inc:262-272, 499-504). That line is missing, so `job()` never ran and `running` stayed false:
     `rc = RingFailed` (line 743), or `Owner`/`IO` from a failing `current()` check. The ring start's `RingResult` (error, rptr,
     power/status words) **is never logged or published on the service path**. It lives only in a local `Report r`. This is a
     diagnostic gap.
   - 775-789: `rc != DecodeFailed`, so not recoverable. Then `stop()` runs, and line **788 `s->uncertain=true; uncertain=true;`**.
     The session slot stays claimed, which is why VCNSessions shows "1 of 8 live".
   - 794: `fill(s,o)`. The reply to this first CREATE carries reason RingFailed (or similar). The bridge log in the brief starts
     after this call.
5. Next service call: `serviceCall` line 155 (`if(n48vcn48::faulted()) state.quarantined=true`) and line 166 set flag bit 4.
   `faulted()` returns `uncertain` (vcn_service_backend.inc:30). From then on: CREATE gets Quarantined / 0xe00002d8, and STATUS
   gets rc 0 with the quarantine bit (the bridge prints "service-disabled-or-quarantined").

Side note: 0xdeadbeef in `UVD_STATUS`/`VCPU_CNTL` right after PowerUpVcn (log 2755) is probably normal. The VCPU domain is still
gated until the DPG start, and `POWER_STATUS` reads 1 and `IPX_DLDO_STATUS` 0x7e. There is no Navi 48 snapshot to compare with
(open question).

## 2. Every place where Navi 44 / gfx1200 / "not proven" behaves differently

Search: `grep -rn 'Navi 44|n44|N44|7590|gfx1200' amd/vcn*`. The VCN service, ring, firmware and decode code has **no** card check.
The differences:

| Where | What | Deliberate gate, or missing support? |
|---|---|---|
| vcn_runtime_dcn.inc:123-245 (`vcnrtPstateBegin`, `vcnrtShortVblank`), wired at Navi48Bringup.cpp:2374-2377 | Auto p-state guard, active only with the Navi 44 UCLK floor acknowledged (line 191, 193). It forces `DCHUBBUB_ARB_DRAM_STATE_CNTL` bits 5:4 (allow) only when **one pipe's own** blank is shorter than `ARB_UCLK_PSTATE_WM_A` | **Missing case.** It ignores that the hub's allow signal is the AND over every lit pipe. 3 unsynced pipes get no overlap, so PowerUpVcn is slow and the VCN start fails. Likely root cause |
| vcn_runtime_dcn.inc:87 + vcn_runtime_pure.h:113-128 | `activity` bit 2 (foreign main display, ≤533.25 MHz) admits any 23-250 Hz main. Otherwise only 59-61 Hz | Deliberate. Here activity=0 and main 60 Hz, so it passed |
| vcn_runtime_smu.inc:30-34 | DAL mailbox "idle" also accepts all-zero words (Navi 44 boots without early DAL) | Deliberate relaxation, passed |
| vcn50_dcn.inc:38, vcn60_dcn.inc:4 | VCN50/55/60 brackets ("retained 160Hz owner") only for the Navi 48 4K-160 Hz layouts | Deliberate. Never used on this card; the base path ran |
| vcn_runtime45.cpp:110-115 | prepare() needs discovery count 1, VCN 5.0.0, firmware 0x0910d021 | Passes on Navi 44 (`discovery=1050000`, fw=1) |
| Navi48Bringup.cpp:2253 | `Navi48,VCN50 = "enabled: retained 160Hz owner; baseline-relative DML; reviewer card validation required"` | **A fixed label** written whenever `navi48-vcnrt=2`. Not a status and not a refusal |
| vcn_runtime45.cpp:265-266 (inside `n48vcn50::publish`) | `Navi48,N44VcnPstate` is published only by the VCN55 publisher, never by the base path (`publish45`) | Missing diagnostic: on this card the guard's verdict is invisible |
| log line 1 "profile not yet proven ... survey only unless navi48-n44=<stage>" | Card-wide tester-step gate (native boot, Metal) | Deliberate, already satisfied (n44=17, nativeboot) |

## 3. Quarantine, and "no room" with 1 of 8 live

- What sets it on this path: `uncertain=true` at vcn_service_backend.inc:788 after a failed session start. `serviceCall` then
  copies it into `state.quarantined` (vcn_service_runtime.inc:17, 155). Other setters exist: 820/851/883 (decode, encode or replay
  failures), `n48psp::poisoned()` (699, 892), runtime failures (vcn_runtime_pure.h:148, vcn_runtime.cpp:321), and the VCN50/60
  emergency path (vcn50_runtime.inc:51, 141-146, 172). This is deliberately fail-closed: firmware may still reference the session
  memory, so nothing is freed and there is no retry until reboot.
- The "quarantine (wide)" lines from `native-s1c` (log 2687, 3022) are a **different** feature, the GFX buffer-release quarantine.
  They are unrelated.
- "No room": the kernel never answered Resources. Every later CREATE is refused at vcn_service_runtime.inc:120 (Quarantined, then
  NotReady 0xe00002d8). The bridge words a refused CREATE with rc -1 as "the kernel decoder service has no room", and reports
  "reply-unavailable" when the reply struct is not usable after an error return. The "1 of 8 live" entry is the session of the
  failed CREATE, kept claimed by line 788. Once its owner closes, `drain()` drops it (vcn_service_backend.inc:895).

## 4. Why powering the VCN changes display clocks, and pipe safety

- `DFS=19/19->19/a`: the second number is the DCF clock DID (reg 0x16e72; vcn_runtime.cpp:172). 0x19 = 180 MHz, 0xa = 450 MHz
  (VCO 4.5 GHz). **The PMFW does this inside PowerUpVcn.** The kernel writes no DCN clock on this path: `vcnrtDisplayAcquire`
  takes software locks only (vcn_runtime_dcn.inc:46-66), `vcnrtDisplaySample` only reads (72-122), and `vcnrtPstateBegin`
  wrote nothing this boot (no short blank). The tester saw the same 0x19 -> 0xa with a clean display (NAVI44_NOTES.md:201-203).
  `execute()` requires `dfsD==25` before an up and after a down (vcn_runtime_pure.h:155, 163).
- `OTGdelta 6,6,6 -> 6,7,6` is **sampling noise**, not a timing change. Seven frame-counter edges fit in a 101 ms window at 60 Hz
  (6 x 16.67 ms = 100 ms). The 17:39 boot shows 6 -> 6 on every pipe (Mac log line 2801).
- "baseline-relative DML" and "retained 160Hz owner" are the static label above. The DML/bracket code (vcn50_dcn.inc,
  vcn55_dcn.inc, vcn60_dcn.inc, vcn_dml46_host.c) does not run on this card.
- Pipe-1 flicker: the most likely cause is the PMFW's DCFCLK/FCLK transition (and its 1.45 s wait for a p-state window) while
  three unsynced pipes scan out. A change outside pipe 1's blank can underflow its hub fetch, which gives garbage or other
  surfaces. The kernel cannot skip this, because the PMFW decides it. Options that could make it pipe-safe:
  - (a) Pre-raise DCFCLK at boot with a DAL `SetHardMinByFreq`, the same mailbox path the 600 MHz DISPCLK/DPPCLK floors already use
    (log 364-370, `navi48-n44disp`). The DF/DCF clock is then already at its VCN level, and PowerUpVcn changes nothing under scanout.
    This needs the DCFCLK clock id for SMU 14.0.2's DAL table (not checked).
  - (b) Hold FCLK too (`navi48-n44mem=3`), so the forced "allow" window has no memory-clock switch to make.
  - (c) Keep the VCN up (the idle timeout is already 120 s, vcn_runtime_pure.h:107) so transitions are rare.

## 5. Proposed minimal change

### Step 0: no code (test first)

```
sudo nvram navi48-gva=1 navi48-vcnrt=2 navi48-n44vcn=3      # 3 = force "p-state allowed" and keep it (proven on a tester's card)
# optional, safer for the display: also hold FCLK
sudo nvram navi48-n44mem=3
# reboot, then play the 4K HEVC aerial / a 1080p HEVC clip
```

The UCLK floor is already acknowledged (log 345), which `vcnrtPstateBegin` requires (vcn_runtime_dcn.inc:193).

### Step 1: diagnostics (no behaviour change)

```diff
--- a/kernel/navi48-bringup/src/amd/vcn_service_backend.inc
+++ b/kernel/navi48-bringup/src/amd/vcn_service_backend.inc
@@ (CREATE, after line 794: n48psp::release();fill(s,o);...)
   n48psp::release();fill(s,o);if(l.enc)encReport();else decReport();
+  if(rc!=Code::Ok&&!running){const auto&g=r.test.ring;   // the ring start was silent: say why (once per boot is enough)
+   static uint32_t said=0;if(said++<4)AMDGPU_LOG("vcnrt","create: ring start FAILED code %u: ring error %u boot %u sram %u rptr %u->%u waited %u us power %#x/%#x status %#x stop %u (rptr %u wptr %u)",
+    uint32_t(rc),uint32_t(g.error),g.bootReady,g.sramApplied,g.rptrBefore,g.rptrAfter,g.waitedUs,g.powerAfterStart,g.powerAfterTest,g.statusAfterTest,g.stopped,g.stopRptr,g.stopWptr);}
--- a/kernel/navi48-bringup/src/amd/vcn_runtime45.cpp
+++ b/kernel/navi48-bringup/src/amd/vcn_runtime45.cpp
@@ publish45(), after AMDGPU_LOG("vcnrt","%s",line);
  AMDGPU_LOG("vcnrt","%s",line);
+ {char ps[260];n48dcn::vcnrtPstateReport(ps,sizeof ps);if(ps[0])s.setProperty("Navi48,N44VcnPstate",ps);}   // the base path ran the guard too
```

### Step 2: the fix (if step 0 proves it)

```diff
--- a/kernel/navi48-bringup/src/amd/vcn_runtime_dcn.inc
+++ b/kernel/navi48-bringup/src/amd/vcn_runtime_dcn.inc
@@ static bool vcnrtShortVblank() {
  gVcnrtAuto.lastVbUs=minUs==UINT32_MAX?0u:minUs;
+ // The hub raises "p-state allowed" only while EVERY lit pipe is in its blank; pipes that are not frame-locked rarely share one
+ // (3 displays, 18 Dec 2026: PowerUpVcn 1.45 s, ring start failed). shortcut: any 2+ lit pipes count as short; upgrade to a real overlap test.
+ if(__builtin_popcount(gVcnrtAuto.lastMask)>=2)shortVb=true;
  if(shortVb)gVcnrtAuto.shortSeen++;
```

This changes behaviour only on Navi 44 with the UCLK floor and `navi48-n44vcn` absent or 0 (line 191). It reuses the forcing
already proven on a card (value 3).

### Risks

- **Display disturbance:** "allowed" stays forced for the rest of the boot. With the UCLK floor, the UCLK switch is a no-op, but the
  PMFW may still move FCLK or DCFCLK under scanout, which can flicker or underflow. Holding FCLK (`navi48-n44mem=3`) reduces this.
  Dropping the forced bits when VCN powers down is a follow-up. Today the auto mode only restores them when no short blank is seen.
- **GPU hang:** if the ring still fails, the existing fail-closed path quarantines and stops. A failed stop leaves `uncertain`, and
  the engine stays off until reboot. No retry loop exists.
- **Panic:** unlikely. No new memory paths; one register write that already runs on Navi 44 testers.
- **If n44vcn=3 does not help:** the cause is elsewhere: VCPU boot, or a DCLK/VCLK that never comes up on Navi 44 SMU 14.0.2. The
  step 1 log line will show which (`boot`/`sram`/`rptr`/`power`/`status`).

### What proves it worked

- Log (`/Library/Logs/RDNA4/n48-log-*.txt`): no "create: ring start FAILED". The auto mode logs "VCNRT p-state auto: OTGx ...
  (allow forced and kept)". No "decoder job FAILED".
- `ioreg -l -w0 | grep Navi48,` (no sudo):
  - `VCNServiceLastReply` flags without bit 4: `...480` + 3 = 0x14483, not 0x14487.
  - `VCNSessions` shows live sessions that change with the video.
  - `N44VcnPstate` "auto: ... allow forced 1 time(s), kept 1" (after step 1), or "trial 3: ..." for the NVRAM test.
- The bridge log (`/usr/bin/log show --predicate 'subsystem == "com.navi48.va"'`) shows CREATE rc=0 and no software fallback.
  VTDecoderXPCService CPU drops from about 600-1250 % to a few %.
- Display check: watch MAG #2 (pipe 1) during the first decode. Compare `DFS` in the next `VCNRT up` line.

## Confidence and open questions

- **High:** the failure point. Firmware loads, then the ring start fails before any job, then line 788 sets `uncertain`. Selector
  43 is STATUS, the 0x14487 flags mean quarantined, and 0xe00002d8 means NotReady/Quarantined.
- **Medium:** the root cause is the multi-display p-state signal. The 1.45 s PowerUpVcn and the tester's n44vcn=1 vs =3 result
  match. But the exact `RingError` is not logged, and the deadbeef register reads have no Navi 48 baseline.
- Open questions:
  - Did the Chinese tester's working setup have one display? Probably yes.
  - Is `vcnrtShortVblank` reading pipe 1/2 correctly on this fork's display patches?
  - What is the DCFCLK DAL clock id for a pre-raise?
  - Does the pipe-1 flicker persist with forced allow plus FCLK floor?
- Not checked: the bridge (bridge.md) and the Linux comparison (reference.md).
