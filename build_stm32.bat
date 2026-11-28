@echo off
set "GCC_PATH=C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin"
set "MAKE_PATH=C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615\tools\bin"
set "PATH=%GCC_PATH%;%MAKE_PATH%;%PATH%"

cd /d "%~dp0Debug"
echo [*] Building STM32 firmware...
make.exe -j4 all
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] Build failed!
    exit /b %ERRORLEVEL%
)

echo [*] Creating raw binary...
arm-none-eabi-objcopy.exe -O binary Robot_Drive_Clean.elf Robot_Drive_Clean.bin
if %ERRORLEVEL% NEQ 0 (
    echo [ERROR] objcopy failed!
    exit /b %ERRORLEVEL%
)

echo [SUCCESS] Robot_Drive_Clean.bin built successfully!
dir Robot_Drive_Clean.bin | findstr "Robot_Drive_Clean.bin"
