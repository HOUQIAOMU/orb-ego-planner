"""Real --check: map inflation must cover configured body geometry; no output side effects."""
from pathlib import Path
import binascii
import struct
import subprocess
import sys
import tempfile
import zlib


def png(path, depth=False):
    def chunk(kind, payload):
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', binascii.crc32(kind + payload) & 0xffffffff)
    row = b'\x00' + (b'\x03\xe8' * 3 if depth else b'\x80\x90\xa0' * 3)
    path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', 3, 1, 16 if depth else 8, 0 if depth else 2, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(row)) + chunk(b'IEND', b''))


with tempfile.TemporaryDirectory(prefix='ego-inflation-check-') as temporary:
    root = Path(temporary)
    (root / 'vocabulary').write_text('preflight only\n')
    camera = root / 'camera.yaml'
    camera.write_text('%YAML:1.0\nFile.version: "1.0"\nCamera.type: "Rectified"\nCamera.width: 3\nCamera.height: 1\nCamera.fps: 15\nCamera.RGB: 0\nCamera1.fx: 2.\nCamera1.fy: 2.\nCamera1.cx: 1.\nCamera1.cy: 0.\nRGBD.DepthMapFactor: 1000.\n')
    png(root / 'rgb.png')
    png(root / 'depth.png', True)
    (root / 'associations.txt').write_text('1.0 rgb.png 1.0 depth.png\n1.1 rgb.png 1.1 depth.png\n')
    map_file = root / 'map.yaml'
    planning = root / 'planning.yaml'
    output = root / 'unused'
    args = [sys.argv[1], '--vocabulary', str(root / 'vocabulary'), '--camera', str(camera),
            '--map-config', str(map_file), '--planning-config', str(planning),
            '--dataset', str(root), '--output', str(output), '--check', '--no-viewer']
    for inflation, body, expected in [('[0.1,0.1,0.1]', '[0.05,0.05,0.05]', 0),
                                      ('[0.1,0.02,0.1]', '[0.05,0.05,0.05]', 2),
                                      ('[0.,0.,0.]', '[0.,0.,0.]', 0)]:
        map_file.write_text('%YAML:1.0\nsize_m: [2.,2.,2.]\nresolution_m: 0.1\ninflation_m: ' + inflation + '\nmin_ray_m: 0.1\nmax_ray_m: 4.5\nmax_age_sec: 0.5\np_hit: 0.7\np_miss: 0.35\np_min: 0.12\np_max: 0.97\np_free: 0.35\np_occ: 0.8\nframe_id: "slam_local"\n')
        planning.write_text('half_extent: ' + body + '\n')
        result = subprocess.run(args, capture_output=True, text=True, timeout=15)
        assert result.returncode == expected, result.stdout + result.stderr
        if expected == 2:
            assert 'inflation_m must cover planning half_extent' in result.stderr, result.stderr
        assert not output.exists()
print('PASS map inflation covers body geometry and --check has no output side effects')
