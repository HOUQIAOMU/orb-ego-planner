"""Exercise UART silence and CRC corruption without touching the physical device."""
import csv
import os
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from check_capture import checksum

seq = 0
def send(mid, payload, corrupt=False):
    global seq
    body = bytes([len(payload),0,0,seq,1,197]) + mid.to_bytes(3,'little') + payload
    seq = (seq + 1) % 256
    crc = checksum(body + bytes([91 if mid==331 else 85]))
    os.write(master,b'\xfd'+body+struct.pack('<H',crc ^ int(corrupt)))

def odom(i, reset=0):
    data=bytearray(233)
    struct.pack_into('<Qffff',data,0,i*10000,0,0,0,1)
    data[228:]=bytes([20,12,reset,0,80])
    send(331,data)
    time.sleep(.025)

master, slave=pty.openpty()
with tempfile.TemporaryDirectory() as root:
    with subprocess.Popen([sys.argv[1],'--port',os.ttyname(slave),'--record',root,
                           '--seconds','6'],stdout=subprocess.PIPE,text=True) as p:
        assert 'RX only' in p.stdout.readline()
        assert 'Log:' in p.stdout.readline()
        for i in range(1,6): odom(i)
        for _ in range(8):
            send(132,bytes(14))
            time.sleep(.05)
        for _ in range(15):
            send(132,bytes(14),True)
            time.sleep(.05)
        for i in range(6,11): odom(i)
        for i in range(1,6): odom(i,1)
        p.send_signal(signal.SIGINT)
        output=p.communicate(timeout=3)[0]
        print(output)
        assert p.returncode==0 and 'crc_bad=15' in output
    with next(Path(root).glob('*/status.csv')).open() as f:
        rows=list(csv.DictReader(f))
    expect=iter(['OK','ODOM_TIMEOUT','LINK_TIMEOUT','OK','RESET','OK','STOPPED'])
    wanted=next(expect)
    for r in rows:
        if r['reason']==wanted: wanted=next(expect,None)
        assert (r['usable']=='1') == (r['tracking']=='TRACKING' and r['link']=='RECEIVING')
    assert wanted is None, wanted
    assert rows[-1]['resets']=='1'
os.close(master)
os.close(slave)
