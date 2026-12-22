#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
python3 -m pip install --quiet pyinstaller
python3 -m PyInstaller --noconfirm --clean --onefile --windowed --exclude-module PIL --exclude-module numpy --name InfraCoop-EmergencyResponse main.py
python3 -m PyInstaller --noconfirm --clean --onefile --console --exclude-module PIL --exclude-module numpy --name InfraCoop-CLI main.py
echo "dist/InfraCoop-EmergencyResponse  (GUI)"
echo "dist/InfraCoop-CLI                (RSU server / headless)"
