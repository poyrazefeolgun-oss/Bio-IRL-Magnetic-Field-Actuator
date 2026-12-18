# -*- mode: python ; coding: utf-8 -*-
from pathlib import Path
from PyInstaller.utils.hooks import collect_all, collect_submodules, collect_dynamic_libs
root = Path(SPECPATH)
datas, binaries, hiddenimports = collect_all('customtkinter')
datas += [(str(root / 'assets/default_dynamic_calibration_profile.csv'), 'assets')]
datas += [(str(root / 'assets' / name), 'assets') for name in ('helmholtz.json', 'helmholtz_x_biased.json')]
hiddenimports += collect_submodules('pydualsense') + ['hidapi']
binaries += collect_dynamic_libs('pydualsense')
a = Analysis([str(root/'helmholtz_gui.py')], pathex=[str(root)], binaries=binaries,
             datas=datas, hiddenimports=hiddenimports, excludes=[], noarchive=False)
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, a.binaries, a.datas, [], name='MagneticControlHelmholtz',
          console=False, debug=False, strip=False, upx=True)
