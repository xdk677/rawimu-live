import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import zipfile


ROOT = Path(__file__).resolve().parents[1]
FIXTURES = (('M21', 'rawimu_test.dat'), ('M22', 'rawimua_ascii.dat'), ('M22P', 'gpimu_test.dat'))


class BuildTests(unittest.TestCase):
    @unittest.skipUnless(os.name == 'nt', 'Windows build script')
    def test_rebuild_preserves_existing_distribution_and_omits_local_data(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            for item in ('build_exe.bat', 'RELEASE.md', 'LICENSE'):
                shutil.copy(ROOT / item, root)
            for item in ('examples', 'docs/images'):
                (root / item).mkdir(parents=True)
            for item in ('examples/imu_models.example.json', 'examples/formats.example.json',
                         'docs/protocol.md'):
                shutil.copy(ROOT / item, root / item)
            for image in (ROOT / 'docs/images').glob('*.png'):
                (root / 'docs/images' / image.name).touch()
            (root / 'docs/images/local.png').touch()
            (root / 'examples/private.dat').touch()
            # Stand in for the freezer so a second build is cheap and any
            # attempt to reuse the existing application folder is visible.
            (root / 'PyInstaller.py').write_text(
                "from pathlib import Path\nimport sys\n"
                "out = Path(sys.argv[sys.argv.index('--distpath')+1]) / 'RawImuLive'\n"
                "out.mkdir(parents=True)\n(out / 'RawImuLive.exe').touch()\n")
            for run in range(2):
                result = subprocess.run(['cmd.exe', '/d', '/c', 'build_exe.bat'],
                                        cwd=work, env=dict(os.environ, PYTHON=sys.executable),
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
                self.assertEqual(result.returncode, 0, result.stdout)
                if run == 0:
                    recording = root / 'dist/release/RawImuLive/Recordings/test.dat'
                    recording.parent.mkdir()
                    recording.write_bytes(b'keep')
            self.assertEqual(recording.read_bytes(), b'keep')
            archives = list((root / 'dist').glob('release*/*.zip'))
            self.assertEqual(len(archives), 2)
            for archive in archives:
                with zipfile.ZipFile(archive) as package:
                    self.assertIn('RawImuLive/RELEASE.md', package.namelist())
                    self.assertFalse(any(n.endswith(('.dat', 'local.png')) for n in package.namelist()))


@unittest.skipUnless(os.environ.get('RAWIMU_RELEASE_EXE'), 'set RAWIMU_RELEASE_EXE for EXE acceptance')
class ReleaseAcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.exe = Path(os.environ['RAWIMU_RELEASE_EXE']).resolve()
        self.assertTrue(self.exe.is_file(), self.exe)

    def test_templates_licenses_and_manual_links_are_shipped(self):
        for item in ('assets/f22/COPYING', 'assets/f22/source.json', 'LICENSE',
                     'RELEASE.md', 'formats.example.json', 'imu_models.example.json'):
            self.assertTrue((self.exe.parent / item).is_file(), item)
        for name in ('RELEASE.md', 'docs/protocol.md'):
            manual = self.exe.parent / name
            for link in re.findall(r'\]\(([^)]+)\)', manual.read_text(encoding='utf8')):
                if not link.startswith(('https://', 'http://', '#')):
                    self.assertTrue((manual.parent / link).is_file(), link)

    def test_directory_exe_replays_fixtures_and_rejects_invalid_data(self):
        from test_gpimu import gp_line

        def check(model, path, expected):
            with self.subTest(model=model, fixture=path.name):
                result = subprocess.run(
                    [str(self.exe), '--selftest', '--imu', model, '--replay', str(path)],
                    cwd=str(self.exe.parent), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    timeout=30)
                self.assertEqual(result.returncode, expected, result.stdout)

        for model, fixture in FIXTURES:
            check(model, ROOT / 'examples' / fixture, 0)
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / 'gpimu.dat'
            path.write_bytes(gp_line())
            check('M22P', path, 0)
            path.write_bytes(b'no valid frames')
            check('M22P', path, 2)

    def test_exe_quick_dat_matches_tcp_bytes_and_stops_on_second_f8(self):
        from pywinauto import Application
        from PIL import Image

        def wait_until(predicate, message):
            deadline = time.monotonic() + 3
            while not predicate():
                if time.monotonic() >= deadline:
                    self.fail(message)
                time.sleep(.05)

        # Use a private profile and target only the process that this test starts.
        build = ROOT / 'build'
        build.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=str(build)) as tmp, socket.socket() as server:
            folder = Path(tmp) / 'RawImuLive' / 'Recordings'
            folder.mkdir(parents=True)
            screenshot = Path(tmp) / 'window.png'
            server.bind(('127.0.0.1', 0))
            server.listen(1)
            server.settimeout(15)
            args = [str(self.exe), '--source', 'tcp_client', '--host', '127.0.0.1',
                    '--network-port', str(server.getsockname()[1]), '--renderer', 'canvas',
                    '--snapshot', str(screenshot), '--snapshot-delay', '8']
            proc = subprocess.Popen(args, cwd=tmp, env=dict(os.environ, LOCALAPPDATA=tmp))
            try:
                peer, _ = server.accept()
                with peer:
                    window = Application().connect(process=proc.pid).window(title_re='RAWIMU Workbench.*')
                    window.wait('ready', timeout=5)
                    window.send_keystrokes('{F8}')
                    wait_until(lambda: any(folder.glob('*.dat')), 'F8 did not start DAT recording')
                    recording, = folder.glob('*.dat')
                    data = b'\x00\xffunframed\r\n' + (ROOT / 'examples/rawimu_test.dat').read_bytes()
                    peer.sendall(data)
                    wait_until(lambda: len(recording.read_bytes()) >= len(data) - 8192, 'TCP input not recorded')
                    window.send_keystrokes('{F8}')
                    # Windows denies a rename while the writer still owns the file.
                    closed = folder / 'closed.dat'
                    def recording_closed():
                        try:
                            recording.rename(closed)
                            return True
                        except PermissionError:
                            return False
                    wait_until(recording_closed, 'F8 did not close DAT recording')
                    peer.sendall(b'after stop\r\n')
                    self.assertEqual(proc.wait(timeout=15), 0)
                self.assertTrue(closed.read_bytes() == data, 'received bytes differ from saved DAT')
                with Image.open(screenshot) as image:
                    self.assertGreater(image.width, 1000)
                    image.verify()
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=5)


if __name__ == '__main__':
    unittest.main()
