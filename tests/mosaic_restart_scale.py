"""Destructive fault injection limited to new synthetic data and our own child.

Run with an absolute or relative ct_mosaic executable and a NEW workspace.
The test needs ~5 GiB and uses the same numpy/tifffile setup as mosaic_scale.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time

from mosaic_scale import W, check, generate, write_json


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def verify(exe, root, backend):
    if root.exists():
        raise FileExistsError("Choose a new test directory")
    generate(root)
    pairs = root / 'MosaicPairs'
    dest = root / '断点拼接'
    control = root / '连续对照'
    options = dict(RECONSTRUCTION_RADIUS_PX=W/2, FUSION_BACKEND=backend, TIFF_WRITERS=2)

    def launch(output, name, until=None):
        opts = dict(options, RESUME=output == dest)
        cmd = [exe, '--stitch', root/'mosaic_manifest.json', output, 'Recon', json.dumps(opts)]
        started = time.monotonic()
        with (root / (name+'.log')).open('xb') as log:
            with subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT) as proc:
                if until is None:
                    try:
                        assert proc.wait(timeout=600) == 0, name
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                else:
                    try:
                        while proc.poll() is None and not until():
                            if time.monotonic()-started > 240:
                                raise TimeoutError(name)
                            time.sleep(.01)
                        if proc.poll() is not None:
                            raise RuntimeError(f'{name} exited before the intended interruption')
                    finally:
                        if proc.poll() is None:
                            proc.kill()
                        proc.wait(timeout=30)
        print(name, round(time.monotonic()-started, 3), flush=True)

    def planes():
        return sorted(dest.glob('Slice_*.tif'))

    launch(dest, '01_配准中断', lambda: len(list(pairs.glob('*.json'))) >= 37)
    saved = sorted(pairs.glob('*.json'))
    assert 37 <= len(saved) < 142
    # A corrupt record must be ignored, with its one edge refitted.
    original = saved[0].read_bytes()
    saved[0].write_bytes(original[:15])
    launch(dest, '02_拼接中断', lambda: (dest/'Slice_0000123.tif').exists())
    partial = read(dest/'reconstruction.json')
    assert partial['REGISTRATION']['RESTORED_PAIRS'] == len(saved)-1
    assert len(list(pairs.glob('*.json'))) == 142 and len(planes()) >= 123
    assert read(saved[0])['SHA256'] == json.loads(original)['SHA256']
    count = len(planes())
    # Remove an interior plane and truncate another. All other planes must survive.
    (dest/'Slice_0000017.tif').unlink()
    with (dest/'Slice_0000042.tif').open('rb+') as bad:
        bad.truncate(128)
    original_layers = {f: (f.stat().st_mtime_ns, sha(f)) for f in planes() if f.name != 'Slice_0000042.tif'}
    launch(dest, '03_恢复')
    final = read(dest/'reconstruction.json')
    assert final['RESUMED_SLICES'] == count-2 and final['REGISTRATION']['RESTORED_PAIRS'] == 142
    assert all((f.stat().st_mtime_ns, sha(f)) == record for f, record in original_layers.items())
    check(root, dest)
    # Force fresh pair fitting for the independent control.
    pairs.rename(root/'已验证的配准缓存')
    launch(control, '04_连续对照')
    check(root, control)
    assert final['TILES'] == read(control/'reconstruction.json')['TILES']
    assert len(planes()) == final['SLICES']
    assert all(sha(f) == sha(control/f.name) for f in planes())
    summary = dict(tiles=80, interrupted_pairs=len(saved), invalid_pairs=1, interrupted_slices=count,
                   reused_slices=len(original_layers), replaced=2, verified_sha256=len(planes()),
                   registration=read(dest/'validation.json'))
    write_json(root/'中断恢复验收结果.json', summary)
    print(json.dumps(summary, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('exe', type=Path)
    parser.add_argument('root', type=Path)
    parser.add_argument('--backend', choices=['auto', 'cpu', 'cuda'], default='auto')
    args = parser.parse_args()
    verify(args.exe.resolve(), args.root.resolve(), args.backend)
