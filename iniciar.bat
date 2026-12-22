@echo off
cd /d "%~dp0"
python -c "import serial, pymodbus" >nul 2>&1
if errorlevel 1 (
    echo Instalando dependencias Modbus...
    python -m pip install -r requirements.txt
    if errorlevel 1 (
        echo No se pudieron instalar las dependencias.
        pause
        exit /b 1
    )
)
python server.py --host 0.0.0.0
if errorlevel 1 pause
