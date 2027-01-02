"""Reproduce this Windows x64 folder build from a fresh checkout."""
from pathlib import Path
import os,sys,subprocess
os.chdir(Path(__file__).resolve().parent)
if os.name!="nt":raise SystemExit("Use Windows x64 with Python 3.12")
target=Path("dist")/'RawImuLive'
if target.exists():raise SystemExit("Move the previous dist folder before rebuilding")
subprocess.run([sys.executable]+['-m', 'PyInstaller', '--log-level', 'WARN', '--noupx', '--noconfirm', '--onedir', '--name', 'RawImuLive', '--specpath', '.', '--exclude-module', 'scipy', '--exclude-module', 'pytest', '--exclude-module', 'matplotlib', '--exclude-module', 'setuptools.tests', '--windowed', '--exclude-module', 'PyQt5', '--add-data', 'assets;assets', '--hidden-import', 'pyopengltk.win32', '--hidden-import', 'OpenGL.platform.win32', 'src/rawimu_live.py'],check=True)

def add_resources(target):
    import shutil
    from pathlib import Path
    for name in ['Start-Offline.cmd','LICENSE','RELEASE.md','README.md','DELIVERY.md']:
        shutil.copy2(name,target/name)
    for source in Path('examples').glob('*.example.json'):
        shutil.copy2(source,target/source.name)
    for source in [Path('docs/protocol.md'),*Path('docs/images').glob('ui_python_*.png'),
                   *[p for p in Path('assets/f22').iterdir() if p.is_file()]]:
        out=target/source
        out.parent.mkdir(exist_ok=True,parents=True)
        shutil.copy2(source,out)

add_resources(target)
subprocess.run([str(target/'RawImuLive.exe')]+['--help'],check=True,timeout=90,env=dict(os.environ,QT_QPA_PLATFORM="offscreen"))
print("Build and startup check passed",target)
