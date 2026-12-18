#!/bin/sh
# Local patch: macOS hardware-mirrors the 3-display layout at login (and on some display changes). This driver cannot hardware-mirror (a
# mirrored display freezes), and surfaces learned while mirrored land on the wrong pipes. So: extend, then empty the driver's surface table.
# 2026-12-18: also empty it when the video engine (VCN) powers up or down: the power-up makes the surface table learn pictures on the
# wrong monitors (screens swap on the RX 9060 XT with navi48-vcnrt=1); a reset right after it puts every picture back on its own monitor.
# Opt out: touch /usr/local/navi48/local/no-dispguard
B=/usr/local/navi48/local/dispctl
vcn() { ioreg -r -c Navi48Bringup -d 1 -k Navi48,VCNRuntime 2>/dev/null | grep -oE "VCNRT [a-z]+ seq=[0-9]+" | head -1; }
last=""   # empty: the first "up" seen after the guard starts (VCN may power up before it at boot) also resets
while :; do
  if [ ! -f /usr/local/navi48/local/no-dispguard ]; then
    if "$B" 2>/dev/null | grep -q "hwmirror 1"; then
      sleep 2
      r1=$("$B" extend 2>&1 | tail -1); sleep 2; r2=$("$B" m6reset 2>&1 | tail -1)
      logger -t n48dispguard "hardware mirror found: $r1; $r2"
    fi
    now=$(vcn); [ -f /usr/local/navi48/local/no-vcnreset ] && last=$now   # test switch: skip the video-engine reset
    if [ -n "$now" ] && [ "$now" != "$last" ]; then
      sleep 2; r=$("$B" m6reset 2>&1 | tail -1)
      logger -t n48dispguard "video engine changed ($last -> $now): $r"
      last=$now
    fi
  fi
  sleep 5
done
