@echo off
REM Dashboard yang bisa dibuka dari HP (iPhone Personal Hotspot / WiFi yang sama)
cd /d "%~dp0"
python -c "import serial" 2>nul || python -m pip install --user pyserial
python obd_server.py --lan %*
pause
