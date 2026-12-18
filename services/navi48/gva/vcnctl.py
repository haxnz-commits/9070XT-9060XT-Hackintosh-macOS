#!/usr/local/navi48/python/bin/python3
"""Card tool for accel action 110 `vcnrt` (root): status | up | down of the video engine (VCN) power, on demand.
The kernel refuses up/down while a decoder session is live (Busy) and runs the same power transaction (display checks
included) as the idle timer. After the call it prints the driver's Navi48,VCNRuntime line."""
import ctypes as c, subprocess, sys
OPS = {'status': 0, 'up': 1, 'down': 2}
# vcn_runtime_pure.h enum class Code, in order
CODES = ['OK', 'Disabled', 'Argument', 'Busy', 'Device', 'Discovery', 'HighRate', 'Round', 'Held', 'Owner', 'Mailbox', 'Transport', 'Divider', 'Frames', 'Quarantined', 'AlreadyUp', 'NotUp', 'ClosedPhase', 'Timer', 'Closing']
def call(op):
    io = c.CDLL('/System/Library/Frameworks/IOKit.framework/IOKit'); lib = c.CDLL('/usr/lib/libSystem.B.dylib')
    io.IOServiceMatching.argtypes = [c.c_char_p]; io.IOServiceMatching.restype = c.c_void_p
    io.IOServiceGetMatchingService.argtypes = [c.c_uint, c.c_void_p]; io.IOServiceGetMatchingService.restype = c.c_uint
    io.IOServiceOpen.argtypes = [c.c_uint, c.c_uint, c.c_uint, c.POINTER(c.c_uint)]; io.IOServiceOpen.restype = c.c_int
    io.IOConnectCallScalarMethod.argtypes = [c.c_uint, c.c_uint, c.POINTER(c.c_uint64), c.c_uint, c.POINTER(c.c_uint64), c.POINTER(c.c_uint)]
    io.IOConnectCallScalarMethod.restype = c.c_int
    svc = io.IOServiceGetMatchingService(0, io.IOServiceMatching(b'Navi48Bringup')); assert svc, 'no Navi48Bringup'
    conn = c.c_uint(); rc = io.IOServiceOpen(svc, c.c_uint.in_dll(lib, 'mach_task_self_').value, 0, c.byref(conn)); assert rc == 0, hex(rc & 0xffffffff)
    i = (c.c_uint64 * 2)(110, op); o = (c.c_uint64 * 16)(); n = c.c_uint(16)
    r = io.IOConnectCallScalarMethod(conn.value, 13, i, 2, o, c.byref(n)); io.IOServiceClose(conn.value)
    assert r == 0 and n.value == 16, 'IOReturn %#x count %d' % (r & 0xffffffff, n.value)
    code = list(o)[3] & 0xffff
    return code
if __name__ == '__main__':
    if len(sys.argv) != 2 or sys.argv[1] not in OPS: raise SystemExit(__doc__)
    code = call(OPS[sys.argv[1]])
    print('result:', CODES[code] if code < len(CODES) else code)
    line = subprocess.run(['/usr/sbin/ioreg', '-r', '-c', 'Navi48Bringup', '-l'], capture_output=True, text=True).stdout
    for l in line.splitlines():
        if '"Navi48,VCNRuntime"' in l or '"Navi48,VCNSessions"' in l: print(l.strip()[:200])
    sys.exit(0 if code == 0 else 1)
