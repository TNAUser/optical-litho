@echo off
title MT1809 / Pioneer DVR-220L - Flash Custom Firmware v2.5

net session >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] Administrator privileges are required for raw SCSI flashing.
    echo Please right-click this script and select "Run as administrator", or run it from an elevated terminal.
    pause
    exit /b 1
)

set "DRIVE=%~1"
if "%DRIVE%"=="" (
    set /p "DRIVE=Enter target optical drive letter [default F:]: "
)
if "%DRIVE%"=="" set "DRIVE=F:"
if not "%DRIVE:~-1%"==":" set "DRIVE=%DRIVE%:"

echo ====================================================================
echo  MT1809 / Pioneer DVR-220L (QSI DDW-243S) Custom Firmware v2.5
echo  Target Drive: %DRIVE%
echo  WARNING: Ensure the tray is EMPTY and DO NOT power off while flashing!
echo ====================================================================
echo.

python "%~dp0flash_mt1809_fw.py" --drive %DRIVE% --firmware "%~dp0fw_120605_milestone2_v2.5_1MB.bin" --flash

echo.
if %errorlevel% equ 0 (
    echo [DONE] Custom firmware v2.5 flashed and verified successfully!
) else (
    echo [ABORT] Flash failed or cancelled, exit code: %errorlevel%
)
pause
