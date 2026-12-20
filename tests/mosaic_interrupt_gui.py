"""Isolated process-loss tests for both scan modes and CUDA reconstruction.

Use a new test directory. The only processes stopped here are the offscreen
test children spawned by this script. No inherited CT_* options are accepted.
Qt (including the offscreen plugin) and OpenCV must be on the runtime path.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def identity(path):
    return path.stat().st_mtime_ns, hashlib.sha256(path.read_bytes()).hexdigest()


def run(exe, directory, stage, env, interrupt=None):
    with (directory / (stage + '.log')).open('xb') as log:
        with subprocess.Popen([str(exe)], env=env, cwd=directory, stdin=subprocess.DEVNULL,
                              stdout=log, stderr=subprocess.STDOUT) as child:
            try:
                if interrupt is not None:
                    deadline = time.monotonic() + 90
                    while child.poll() is None and not interrupt():
                        if time.monotonic() > deadline:
                            raise TimeoutError(stage)
                        time.sleep(.002)
                    if child.poll() is not None:
                        raise RuntimeError(f'{stage} ended before fault injection')
                    child.kill()
                    child.wait(timeout=15)
                elif child.wait(timeout=150) != 0:
                    raise RuntimeError(f'{stage} failed with exit code {child.returncode}')
            finally:
                if child.poll() is None:
                    child.kill()


def capture(exe, base, env, mode):
    directory = base / mode
    directory.mkdir()
    env = dict(env, CT_UI_SMOKE=str(directory), CT_MOSAIC_ACQUISITION_TEST=str(directory),
               CT_MOSAIC_TEST_MODE=mode)

    def launch(stage, interrupt=None):
        run(exe, directory, 'process-' + stage, dict(env, CT_MOSAIC_TEST_RECOVER=stage), interrupt)

    launch('pause')
    root = directory / 'synthetic-acquisition'
    first = root / 'Tile_0001' / 'scan_manifest.json'
    before = identity(first)
    partial = root / 'Tile_0002'
    run(exe, directory, 'hard-stop', dict(env, CT_MOSAIC_TEST_RECOVER='loss'),
        lambda: (partial / 'Tomo_0000007.tif').exists())
    m = load(root / 'mosaic_manifest.json')
    assert not m['COMPLETED'] and m['ATTEMPT']['INDEX'] == 2
    assert not (partial / 'scan_manifest.json').exists()
    assert load(directory / 'simulated_recovery_state.json')['STATE'] == 'RUNNING'
    files = {f.name: identity(f) for f in partial.glob('*.tif')}
    assert 'Tomo_0000007.tif' in files and len(files) < 15
    launch('loss')
    launch('resume')
    m = load(root / 'mosaic_manifest.json')
    assert m['COMPLETED'] and identity(first) == before
    assert [t['INDEX'] for t in m['TILES']] == [1, 2, 4, 3]
    assert [t['R_DIRECTION'] for t in m['TILES']] == ['forward', 'reverse'] * 2
    assert m['TILES'][1]['DIRECTORY'] == 'Tile_0002_Take_02'
    assert m['TILES'][2]['DIRECTORY'] == 'Tile_0004_Take_02'
    assert files == {f.name: identity(f) for f in partial.glob('*.tif')}
    return dict(interrupted_files=len(files), active=[t['DIRECTORY'] for t in m['TILES']])


def compute(exe, fixture, base, env):
    directory = base / 'compute'
    directory.mkdir()
    root = directory / 'fixture'
    env = dict(env, CT_UI_SMOKE=str(directory), CT_MOSAIC_RECOVERY_TEST='1')
    subprocess.run([fixture, '--fixture', root], env=env, check=True)
    tile = root / 'Tile_0002'
    out = tile / 'Recon'
    run(exe, directory, 'fbp-interrupted', env, lambda: (out / 'Slice_0000.tiff').exists())
    old = load(out / 'reconstruction.json')
    assert old['STATUS'] == 'running'
    scratch = old['MOSAIC_TEMP_STORE']['NAME']
    assert (out / scratch).stat().st_size == 4 * 256 * 64 * 64
    # An unregistered scratch lookalike is not ours, even at the same size.
    unrelated = out / '.ct_projection_store_keepMe.bin'
    with unrelated.open('xb') as f:
        f.truncate((out / scratch).stat().st_size)
    extra = identity(unrelated)
    partial = {f.name: identity(f) for f in out.glob('Slice_*.tiff')}
    first = root / 'Tile_0001' / 'Recon' / 'reconstruction.json'
    assert load(first)['STATUS'] == 'done'
    before = identity(first)
    run(exe, directory, 'complete', env)
    log = (directory / 'recovery.log').read_text(encoding='utf-8-sig')
    assert log.count('Starting queued reconstruction:') == 3 and identity(first) == before
    finished = load(out / 'reconstruction.json')
    assert finished['STATUS'] == 'done' and 'MOSAIC_TEMP_STORE' not in finished
    archived, = tile.glob('Recon_previous_*')
    assert not (archived / scratch).exists() and identity(archived / unrelated.name) == extra
    assert partial == {f.name: identity(f) for f in archived.glob('Slice_*.tiff')}
    result = load(root / 'MosaicRecon_R128' / 'reconstruction.json')
    assert result['COMPLETED'] and result['WRITTEN_SLICES'] == 64
    return dict(preserved=1, partial_slices_preserved=len(partial), requeued=3,
                temporary_store_released=True, unrelated_file_preserved=True, slices=64)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('build', type=Path)
    parser.add_argument('new_directory', type=Path)
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError('Assertions are required for this test')
    env = {k: v for k, v in os.environ.items() if not k.upper().startswith('CT_')}
    env['QT_QPA_PLATFORM'] = 'offscreen'
    ext = '.exe' if os.name == 'nt' else ''
    if os.name == 'nt':
        env['QT_QPA_FONTDIR'] = str(Path(os.environ['WINDIR']) / 'Fonts')
    exe = (args.build / ('ct_workstation_app' + ext)).resolve(strict=True)
    fixture = (args.build / ('ct_mosaic_recovery_tests' + ext)).resolve(strict=True)
    subprocess.run([fixture, '--has-cuda'], env=env, check=True)
    base = args.new_directory.resolve()
    base.mkdir()
    result = {}
    for mode in ('step', 'fly'):
        result[mode] = capture(exe, base, env, mode)
        print(mode, result[mode], flush=True)
    result['fbp'] = compute(exe, fixture, base, env)
    print('fbp', result['fbp'], flush=True)
    (base / 'result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
