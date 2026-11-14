@echo off
REM Start OBD-II dashboard. Add "--demo" to run without the car.
cd /d "%~dp0"
python -c "import serial" 2>nul || python -m pip install --user pyserial
python obd_server.py %*
pause
