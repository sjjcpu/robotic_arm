@echo off
rem ============================================================
rem  check-probe.bat  —— DAPLink 连通性自检（不烧录，只握手）
rem  用法：双击，或在工程根目录执行 daplink\check-probe.bat
rem ============================================================
setlocal
set OPENOCD="C:\Program Files\OpenOCD-20260302-0.12.0\bin\openocd.exe"
set CFG=%~dp0dap-h7.cfg

echo [1/2] 检查调试器能否握手（不需要目标板）...
%OPENOCD% -f "%CFG%" -c "init" -c "shutdown" 2>&1 | findstr /C:"Error" /C:"Info" /C:"stm32h7x.cpu0"
if errorlevel 1 goto fail

echo.
echo [2/2] 探测目标芯片...
%OPENOCD% -f "%CFG%" -c "init" -c "halt" -c "reg pc" -c "shutdown" 2>&1 | findstr /C:"Error" /C:"Info" /C:"pc "
goto end

:fail
echo.
echo ** 握手失败：错误信息在上方。常见原因 **
echo    - unable to find a matching CMSIS-DAP device   -> 探针没被系统识别
echo    - CMSIS-DAP command CMD_INFO failed            -> 探针固件不响应（拔插 USB / 换口 / 换线）
echo    - Error: init mode failed (unable to connect)  -> 探针正常，但目标板问题（供电 / SWDIO-SWCLK 接反）

:end
echo.
pause
