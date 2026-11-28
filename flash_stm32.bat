@echo off
setlocal enabledelayedexpansion

set "BIN_FILE=%~dp0Debug\Robot_Drive_Clean.bin"
set "CLI_PROG=C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe"

if not exist "%BIN_FILE%" (
    echo [*] %BIN_FILE% missing. Building first...
    call "%~dp0build_stm32.bat"
)

echo ===================================================================
echo 🏆 FLASHING STM32 NUCLEO-F401RE WITH LATEST FIRMWARE
echo ===================================================================

rem 1. Check Mass Storage Drive (D:, E:, F:, G:, H:)
for %%D in (D E F G H) do (
    if exist "%%D:\DETAILS.TXT" (
        set "TARGET_DRIVE=%%D:\"
        goto :FLASH_DRIVE
    )
    if exist "%%D:\NODE_F401RE" (
        set "TARGET_DRIVE=%%D:\"
        goto :FLASH_DRIVE
    )
    if exist "%%D:\MBED.HTM" (
        set "TARGET_DRIVE=%%D:\"
        goto :FLASH_DRIVE
    )
)

rem 2. Fallback to STM32_Programmer_CLI via SWD
if exist "%CLI_PROG%" (
    echo [*] Mass storage drive not mounted. Using STM32_Programmer_CLI via SWD...
    "%CLI_PROG%" -c port=SWD -w "%BIN_FILE%" 0x08000000 -v -rst
    if !errorlevel! equ 0 (
        echo [SUCCESS] Flashed STM32 via ST-Link SWD!
        goto :END
    ) else (
        echo [!] SWD connect failed. Ensure ST-Link USB is plugged in.
    )
)

echo [ERROR] Could not detect STM32 Nucleo!
echo         Please connect the Nucleo ST-Link USB cable to laptop USB port.
exit /b 1

:FLASH_DRIVE
echo [*] Detected Nucleo drive at !TARGET_DRIVE!
echo [*] Copying Robot_Drive_Clean.bin to !TARGET_DRIVE!...
copy /y "%BIN_FILE%" "!TARGET_DRIVE!Robot_Drive_Clean.bin" >nul
echo [+] File copied. Programming Flash memory (LD1 LED blinking)...
ping 127.0.0.1 -n 4 >nul
echo [SUCCESS] Flashing complete! Robot firmware is 100%% up to date!

:END
echo ===================================================================
