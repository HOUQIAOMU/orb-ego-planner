"""Linux pseudo-terminal smoke test. No physical device is accessed."""
import csv
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import termios
import time

from check_capture import checksum, inspect


def frame(mid, seq, payload, extra):
    payload = payload.rstrip(b'\0')
    body = bytes([len(payload), 0, 0, seq, 1, 197]) + mid.to_bytes(3, 'little') + payload
    return b'\xfd' + body + struct.pack('<H', checksum(body + bytes([extra])))


def run(root):
    master, slave = pty.openpty()
    original = termios.tcgetattr(slave)
    with subprocess.Popen([sys.argv[1], '--port', os.ttyname(slave), '--record', root,
                           '--seconds', '1'], stdout=subprocess.PIPE, text=True) as app:
        assert 'RX only' in app.stdout.readline()
        od = bytearray(233)
        struct.pack_into('<Q13f', od, 0, 12345, 1, 2, -3, 1, 0, 0, 0, -0.25, 0, 0, 0, 0, 0)
        od[228:] = bytes([20, 12, 3, 0, 95])
        first = frame(331, 11, od, 91)
        dist = frame(132, 12, struct.pack('<IHHH', 500, 2, 1200, 270), 85)
        od[232] = 255
        last = frame(331, 13, od, 91)
        os.write(master, first[:14])
        time.sleep(0.05)
        os.write(master, first[14:] + dist + last)
        stdout, _ = app.communicate(timeout=5)
        print(stdout)
        assert app.returncode == 0 and 'INVALID' in stdout and 'distance_cm=270' in stdout
    assert termios.tcgetattr(slave) == original
    assert not select.select([master], [], [], 0)[0], 'unexpected bytes sent'
    os.close(master)
    os.close(slave)
    folder, = Path(root).iterdir()
    assert (folder / 'raw.bin').read_bytes() == first + dist + last
    inspect(folder)
    with (folder / 'odometry.csv').open() as f:
        a, b = csv.DictReader(f)
        assert a['quality'] == '95' and b['quality'] == '-1'
        assert float(a['vx_mps']) == -0.25 and float(a['z_m']) == -3


with tempfile.TemporaryDirectory() as directory:
    run(directory)
