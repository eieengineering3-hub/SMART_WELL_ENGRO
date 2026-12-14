
@echo off
title Firmware Delta Patch Generator

echo ========================================
echo       Firmware Delta Patch Generator
echo ========================================
echo.

python create_delta_patch.py --base binary\old\firmware.bin --target binary\new\firmware.bin --output update.bin

if %ERRORLEVEL% EQU 0 (
    echo.
    echo [SUCCESS] Delta patch created: update.bin
) else (
    echo.
    echo [ERROR] Failed to create delta patch.
)

echo.
pause
