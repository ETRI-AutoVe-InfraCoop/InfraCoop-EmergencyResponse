@echo off
setlocal
cd /d "%~dp0.."
python -m pip install --quiet pyinstaller || goto :err
python -m PyInstaller --noconfirm --clean --onefile --windowed --exclude-module PIL --exclude-module numpy --name InfraCoop-EmergencyResponse main.py || goto :err
python -m PyInstaller --noconfirm --clean --onefile --console --exclude-module PIL --exclude-module numpy --name InfraCoop-CLI main.py || goto :err
echo.
echo dist\InfraCoop-EmergencyResponse.exe  (GUI)
echo dist\InfraCoop-CLI.exe                (RSU server / headless)
exit /b 0
:err
echo build failed
exit /b 1
