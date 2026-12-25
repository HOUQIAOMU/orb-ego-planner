import csv,sys,struct
from pathlib import Path
from collections import Counter
def checksum(data):
    crc=65535
    for b in data:
        x=(crc^b)&255
        x^=(x<<4)&255
        crc=(crc>>8)^(x<<8)^(x<<3)^(x>>4)
    return crc
def inspect(folder):
    data=(folder/'raw.bin').read_bytes()
    seq=[]; counts=Counter();pos=0; skipped=0; timestamps=[]
    files={132:'distance.csv',331:'odometry.csv'}
    rows={k:list(csv.DictReader((folder/v).open())) for k,v in files.items()}
    while pos<len(data):
        if data[pos]!=253 or pos+12>len(data):
            skipped+=1;pos+=1;continue
        size=12+data[pos+1]
        end=pos+size
        if end>len(data): skipped+=len(data)-pos;break
        msg=int.from_bytes(data[pos+7:pos+10],'little')
        if msg not in files: skipped+=1;pos+=1;continue
        frame=data[pos:end]
        assert checksum(frame[1:-2]+bytes([{132:85,331:91}[msg]]))==int.from_bytes(frame[-2:],'little')
        r=rows[msg][counts[msg]]
        assert [int(r[k]) for k in ['seq','sysid','compid']]==list(frame[4:7])
        p=frame[10:-2].ljust(233,b'\0')
        if msg==132:
            t,lo,hi,d=struct.unpack_from('<IHHH',p)
            assert [int(r[k]) for k in ['time_boot_ms','min_cm','max_cm','current_cm']]==[t,lo,hi,d]
            timestamps.append(t)
        else:
            assert int(r['time_usec'])==int.from_bytes(p[:8],'little')
            assert int(r['quality'])==struct.unpack_from('b',p,232)[0]
            assert int(r['frame_id'])==p[228] and int(r['child_frame_id'])==p[229]
        counts[msg]+=1;seq.append(frame[4]);pos=end+13*(frame[2]&1)
    assert all(len(rows[k])==counts[k] for k in files)
    print(folder,len(data),'bytes, IDs',dict(counts),'unmatched bytes',skipped,'sequence breaks',sum((b-a)%256!=1 for a,b in zip(seq,seq[1:])))
    if len(timestamps)>1:print('distance Hz',1000*(len(timestamps)-1)/(timestamps[-1]-timestamps[0]))
    if rows[331]:print('quality',Counter(a['quality'] for a in rows[331]).most_common(6), 'frames',set((a['frame_id'],a['child_frame_id']) for a in rows[331]))
if __name__=='__main__':inspect(Path(sys.argv[1]))
