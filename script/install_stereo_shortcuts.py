#!/usr/bin/env python3
"""Install the Seeker stereo launchers for the current user's desktop."""
import argparse
from pathlib import Path
import shutil
import subprocess

entries = [
    ('Seeker-FoundationStereo', 'Seeker 双目深度', ''),
    ('Seeker-Fast-FoundationStereo', 'Seeker 四向深度（Fast）', '--fast'),
    ('Seeker-Fast-Live', 'Seeker 实时四向点云', '--live'),
    ('Seeker-Native-Live', 'Seeker 原生四向点云', '--native-live'),
]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--desktop', type=Path, help='Desktop directory (defaults to XDG desktop)')
args = parser.parse_args()
desktop = args.desktop
if desktop is None and shutil.which('xdg-user-dir'):
    value = subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip()
    if value:
        desktop = Path(value)
desktop = desktop or Path.home() / 'Desktop'
desktop.mkdir(parents=True, exist_ok=True)
launcher = Path(__file__).resolve().with_name('start_foundation_stereo.sh')
for stem, name, flags in entries:
    target = desktop / (stem + '.desktop')
    target.write_text(f'[Desktop Entry]\nType=Application\nName={name}\n'
                      f'Exec="{launcher}" --desktop {flags}\nIcon=camera-photo\n'
                      'Terminal=true\nCategories=Science;\n')
    target.chmod(0o755)
    if shutil.which('gio'):
        subprocess.run(['gio', 'set', str(target), 'metadata::trusted', 'true'], check=False)
