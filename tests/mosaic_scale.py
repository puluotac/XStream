"""Offline 8 x 1 x 10 synthetic Mosaic verification. No hardware or sample files."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import tifffile

W, H, DX, DZ = 320, 72, 212, 46
NX, NZ = 8, 10
COORD = 'BL16U2_X0_X90_DETECTOR_ROW_V1'


def write_json(path, value):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False)


def translation(ix, iz):
    # Simulate a skew Z axis plus bounded mechanical errors.
    return ix * DX + iz + ((ix * 3 + iz) % 3), (2 * ix + iz) % 3, iz * DZ + (ix + iz) % 3


def generate(root):
    root.mkdir()
    grid = []
    rng = np.random.default_rng(27614)
    width = W + (NX - 1) * DX + 20
    depth = H + (NZ - 1) * DZ + 6
    raw = rng.standard_normal((depth, W+4, width), dtype=np.float32)
    # Correlated features throughout the stack, including both long vertical
    # chains and horizontal neighbours. No dependence on acquisition order.
    for axis in (2, 1, 0):
        raw += .32*(np.roll(raw, 1, axis)+np.roll(raw, -1, axis))
    params = {'IO': {'RECON_METHOD': 'OfflineFBP', 'SAVE_DEPTH': '32bit'},
              'GEOMETRY': {'VOL_W': W, 'VOL_H': H, 'COR_SHIFT': 0},
              'PREPROCESS': {'EDGE_EXTEND_PX': 256, 'TAPER_WIDTH': 0}}
    for iz in range(NZ):
        for ix in range(NX) if iz % 2 == 0 else reversed(range(NX)):
            name = f'Tile_{iz * NX + ix + 1:04}'
            directory = root/name/'Recon'
            directory.mkdir(parents=True)
            x, y, z = translation(ix, iz)
            for i in range(H):
                tifffile.imwrite(directory/f'Slice_{i:04}.tiff', raw[z+i, y:y+W, x:x+W],
                                 photometric='minisblack', metadata=None)
            write_json(directory/'reconstruction.json',
                       {'STATUS': 'done', 'SLICE_COORDINATE_SYSTEM': COORD, 'ACTUAL_PARAMETERS': params})
            grid.append({'DIRECTORY': name, 'IX': ix, 'IY': 0, 'IZ': iz, 'COMPLETED': True,
                         'ACTUAL_CONTROLLER_UM': {'X0': -ix * DX, 'X90': 0, 'Z': iz * DZ}})
    write_json(root/'mosaic_manifest.json',
               {'TYPE': 'CT_STREAM_MOSAIC', 'COMPLETED': True, 'CONFIG': {'PIXEL_UM': 1.},
                'X0_COUNT': NX, 'X90_COUNT': 1, 'Z_COUNT': NZ, 'IMAGE_WIDTH': W, 'IMAGE_HEIGHT': H,
                'ORIGIN_CONTROLLER_UM': [0, 0, 0], 'TILES': grid})


def check(root, out):
    record = json.loads((out/'reconstruction.json').read_text(encoding='utf-8'))
    assert record['COMPLETED'] and record['WRITTEN_SLICES'] == record['SLICES']
    fit = record['REGISTRATION']
    assert fit['STATUS'] == 'registered' and fit['ACCEPTED_PAIRS'] == 142 and fit['ACCEPTED_Z_PAIRS'] == 72
    errors = []
    for tile in record['TILES']:
        ix, iz = tile['IX'], tile['IZ']
        origin = np.array(tile['OUTPUT_ORIGIN_PX']) + record['OUTPUT_ORIGIN']
        errors.append(float(np.linalg.norm(origin - translation(ix, iz))))
    assert len(errors) == 80 and max(errors) < 1, max(errors)
    ox, oy, oz = record['OUTPUT_ORIGIN']
    # Check features never used for the registration at all 80 tile centres.
    residual = []
    if record['SLICES'] == record['FULL_OUTPUT_SLICES']:
        for tile in record['TILES']:
            x,y,z = translation(tile['IX'],tile['IZ'])
            index = z+H//2-oz+1
            plane = tifffile.memmap(out/f'Slice_{index:07}.tif', mode='r')
            original = tifffile.memmap(root/tile['DIRECTORY']/'Recon'/f'Slice_{H//2:04}.tiff', mode='r')
            a,b = W//2-32,W//2+32
            region = plane[a+y-oy:b+y-oy, a+x-ox:b+x-ox]
            truth = original[a:b,a:b]
            residual.append(float(np.linalg.norm(region-truth)/np.linalg.norm(truth)))
        assert max(residual) < .25, max(residual)
    result = {'matched': fit['ACCEPTED_PAIRS'], 'across_z': fit['ACCEPTED_Z_PAIRS'],
              'median_translation_error': float(np.median(errors)), 'max_translation_error': max(errors),
              'max_relative_error': max(residual, default=None), 'shape': [record['WIDTH'],record['HEIGHT'],record['SLICES']],
              'registration_seconds': fit['SECONDS'], 'fusion_seconds': record['FUSION_SECONDS']}
    write_json(out/'validation.json', result)
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('exe', type=Path)
    parser.add_argument('root', type=Path, help='New directory for an independent synthetic test')
    parser.add_argument('--backend', choices=['auto','cpu','cuda'], default='auto')
    parser.add_argument('--reuse-input', action='store_true')
    parser.add_argument('--output', default='Stitched')
    args = parser.parse_args()
    target = args.root/args.output
    if not args.reuse_input:
        generate(args.root)
    assert not target.exists()
    started = time.monotonic()
    with (args.root/(args.output+'.log')).open('x', encoding='utf-8') as log:
        subprocess.run([args.exe, '--stitch', args.root/'mosaic_manifest.json', target, 'Recon',
                        json.dumps({'RECONSTRUCTION_RADIUS_PX': W/2, 'FUSION_BACKEND': args.backend})],
                       stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, check=True)
    print('Wall time', time.monotonic()-started)
    check(args.root, target)
