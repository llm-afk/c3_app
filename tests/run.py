"""Build and run host regressions without opening a hardware adapter."""
import argparse
from pathlib import Path
import subprocess
import tempfile

from model_sources import APP, AXIS, CONTROL, CFLAGS


def compile_test(folder, name, sources, flags=CFLAGS):
    exe = folder / (name + '.exe')
    subprocess.run(['gcc', *flags, f'tests/{name}.c', *sources, '-lm', '-o', exe],
                   cwd=APP, check=True)
    return exe


def control_tests(folder, cycles):
    calibration = compile_test(folder, 'calib_test', ['axis/axis_encoder_calib.c', 'axis/axis_encoder_pair.c', 'axis/axis_misc.c'])
    subprocess.run([calibration], check=True, timeout=60)
    axis = compile_test(folder, 'axis_test', ['app/sys_fault.c', *AXIS])
    subprocess.run([axis], check=True, timeout=30)
    for case in ('boot-1', 'boot-2', 'boot-3', 'supply', 'ntc', 'hot', 'config', 'winding', 'dma', 'deadline', 'window'):
        subprocess.run([axis, case], check=True, timeout=15)

    pdo = compile_test(folder, 'pdo_test', CONTROL)
    subprocess.run([pdo], check=True, timeout=30)
    dispatch = compile_test(folder, 'can_task_test', ['app/com_can.c', *CONTROL])
    for node in (1, 16, 127):
        subprocess.run([dispatch, str(node)], check=True, timeout=15)
    interaction = compile_test(folder, 'interaction_test', CONTROL)
    subprocess.run([interaction, str(cycles)], check=True, timeout=30+cycles//100)
    observer = compile_test(folder, 'observer_test', ['axis/axis_resistance.c','axis/axis_protection.c'])
    subprocess.run([observer], check=True, timeout=60)


def storage_tests(folder, args):
    db = APP / 'third_party/flashdb'
    flash = folder / 'params.bin'
    # FlashDB uses unsigned long for small member offsets on Win64.
    options = [flag for flag in CFLAGS if flag not in ('-Wall','-Wextra','-Werror')]
    options += ['-Wno-pointer-to-int-cast', '-Iplatform', '-Ithird_party/flashdb/inc',
                '-Ithird_party/flashdb/fal/inc']
    sources = ['app/sys_params.c', *CONTROL,
               *(db / 'src' / (name + '.c') for name in ['fdb','fdb_kvdb','fdb_utils']),
               *(db / 'fal/src' / (name + '.c') for name in ['fal','fal_flash','fal_partition'])]
    params = compile_test(folder, 'params_test', sources, options)
    for image in args.params_image:
        if image.stat().st_size != 90112:
            raise ValueError(f'Expected 90112 bytes in {image}')
        print(f'Replay {image}', flush=True)
        subprocess.run([params, 'inspect', image.resolve()], check=True, timeout=30)
        with tempfile.TemporaryDirectory() as scratch:
            copy = Path(scratch) / "overlay.bin"
            copy.write_bytes(image.read_bytes())
            checks = [subprocess.check_output([params, action, copy], timeout=30)
                      for action in ("overlay", "overlay-load")]
            if checks[0] != checks[1]:
                raise ValueError("SDO field update affected other parameters after reboot")
            print("PASS short key overlay on backup copy", checks[1].decode().strip())
    for size in [49, 8303, 0x2A000]:
        subprocess.run([params, 'upload', str(size)], check=True, timeout=15)
    subprocess.run([params, 'retry', flash], cwd=APP, check=True, timeout=10)
    for action in ['one', 'one-load', 'save', 'load', 'zero-save', 'zero-load', 'fields', 'reboot-fields']:
        subprocess.run([params, action, flash], check=True, timeout=30)
        if flash.stat().st_size != 90112:
            raise ValueError('The FlashDB test did not produce a full 88 KiB image')
    snapshots = folder / 'checkpoints.bin'
    subprocess.run([params, 'checkpoints', snapshots], check=True, timeout=30)
    count, remainder = divmod(snapshots.stat().st_size, 90112)
    if remainder or count < 50:
        raise ValueError('Incomplete FlashDB checkpoints')
    with snapshots.open('rb') as series:
        for point in range(count):
            flash.write_bytes(series.read(90112))
            try:
                subprocess.run([params, 'powercut', flash], check=True, timeout=5)
            except subprocess.SubprocessError:
                print(f'FlashDB interruption failure at checkpoint {point}/{count}', flush=True)
                raise
    print(f'PASS FlashDB {count} power cuts during encoder replacement and GC; reboot and rewrite')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params-image', type=Path, action='append', default=[],
                        help='Replay a 88 KiB FlashDB parameter backup (read only)')
    parser.add_argument('--cycles', type=int, default=100,
                        help='Number of randomized control sessions')
    args = parser.parse_args()
    if not 1 <= args.cycles <= 10000000:
        parser.error('Expected 1 to 10000000 cycles')
    with tempfile.TemporaryDirectory() as tmp:
        control_tests(Path(tmp), args.cycles)
        storage_tests(Path(tmp), args)


if __name__ == '__main__':
    main()
