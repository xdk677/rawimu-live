"""Run the source suite and, optionally, a locally built Windows ZIP."""
import argparse
import os
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile


ROOT = Path(__file__).resolve().parents[1]


def run_tests():
    sys.path[:0] = [str(ROOT / 'src'), str(ROOT / '.vendor')]
    suite = unittest.defaultTestLoader.discover(str(ROOT / 'tests'))
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.testsRun and result.wasSuccessful() else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, help='test a freshly extracted local build')
    args = parser.parse_args()
    if not args.package:
        return run_tests()

    build = ROOT / 'build'
    build.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=str(build)) as folder:
        with zipfile.ZipFile(args.package) as archive:
            for item in archive.namelist():
                if (not item.startswith('RawImuLive/') or '/Recordings/' in item
                        or item.lower().endswith(('.dat', '.csv', '/formats.json', '/imu_models.json'))):
                    parser.error('unexpected file in package: ' + item)
            archive.extractall(folder)  # Reading every entry also checks its CRC.
        exe = Path(folder) / 'RawImuLive' / 'RawImuLive.exe'
        if not exe.is_file():
            parser.error('missing RawImuLive/RawImuLive.exe')
        os.environ['RAWIMU_RELEASE_EXE'] = str(exe)
        return run_tests()


if __name__ == '__main__':
    raise SystemExit(main())
