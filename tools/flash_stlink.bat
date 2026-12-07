@echo off
rem ========================================
rem  烧录从臂固件（自动清理残留调试进程）
rem ========================================
setlocal

set OCD=C:\Program Files\OpenOCD-20260302-0.12.0\bin\openocd.exe
set CFG=%~dp0daplink\dap-h7.cfg
set ELF=D:\STM32_Project\robotic_arm\cmake-build-debug\robotic_arm.elf

echo [1/3] 清理残留的 openocd / gdb ...
taskkill /F /IM openocd.exe >nul 2>&1
taskkill /F /IM arm-none-eabi-gdb.exe >nul 2>&1
taskkill /F /IM ST-LINK_gdbserver.exe >nul 2>&1
timeout /t 2 >nul

echo [2/3] 检查固件 ...
if not exist "%ELF%" (
    echo   找不到 %ELF%
    echo   请先在 CLion 里 Build
    pause
    exit /b 1
)

echo [3/3] 烧录 ...
"%OCD%" -f "%CFG%" -c "program {%ELF%} verify reset exit"
if errorlevel 1 (
    echo.
    echo   烧录失败。如果提示 "unable to find a matching CMSIS-DAP device"：
    echo     请把无线 DAP 拔下来重新插一次
    pause
    exit /b 1
)

echo.
echo   烧录完成
timeout /t 2 >nul
endlocal