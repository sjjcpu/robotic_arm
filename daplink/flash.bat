@echo off
chcp 65001 >nul
rem ============================================================
rem  flash.bat —— 一键烧录（自动清残留 + 重试 + 失败诊断）
rem
rem  用法：双击，或在工程根目录执行 daplink\flash.bat
rem ============================================================
setlocal enabledelayedexpansion
set "OPENOCD=C:\Program Files\OpenOCD-20260302-0.12.0\bin\openocd.exe"
set "CFG=%~dp0dap-h7.cfg"
set "ELF=%~dp0..\cmake-build-debug\robotic_arm.elf"
rem openocd 的 Tcl 会把反斜杠当转义符，路径必须换成正斜杠
set "ELF=%ELF:\=/%"

if not exist "%OPENOCD%" (
    echo [ERROR] 找不到 openocd: %OPENOCD%
    goto end
)
if not exist "%~dp0..\cmake-build-debug\robotic_arm.elf" (
    echo [ERROR] 找不到固件，请先在 CLion 里 Build 一次
    goto end
)

echo [1/3] 清理占用 3333 端口的残留 openocd ...
for /f "tokens=5" %%p in ('netstat -ano ^| findstr ":3333" ^| findstr LISTENING') do (
    echo       kill PID %%p
    taskkill /f /pid %%p >nul 2>&1
)
rem 顺便清掉可能残留的 gdb
taskkill /f /im gdb.exe >nul 2>&1

set RETRY=0
:attempt
set /a RETRY+=1
echo.
echo [2/3] 第 !RETRY! 次烧录 ...
"%OPENOCD%" -f "%CFG%" -c "program %ELF% verify reset exit" > "%TEMP%\cc_flash.log" 2>&1

findstr /C:"Verified OK" "%TEMP%\cc_flash.log" >nul
if not errorlevel 1 (
    echo [3/3] 完成
    echo.
    echo  FLASH OK
    goto end
)

rem ---- 失败：判断是哪一类问题 ----
findstr /C:"Cannot find a matching CMSIS-DAP" "%TEMP%\cc_flash.log" >nul
if not errorlevel 1 (
    echo  [诊断] 找不到探针：DAPLink 没插 / 没上电 / 被别的程序独占
    goto hint_dap
)

findstr /C:"CMD_INFO failed" "%TEMP%\cc_flash.log" >nul
if not errorlevel 1 (
    echo  [诊断] 探针无响应（CMD_INFO failed）：固件卡死，需要断电重插
    goto hint_dap
)

findstr /C:"Failed to read memory at 0xE000" "%TEMP%\cc_flash.log" >nul
if not errorlevel 1 (
    echo  [诊断] 调试口通了，但读不到内核（DHCSR）—— 目标板问题
    goto hint_target
)

findstr /C:"Examination failed" "%TEMP%\cc_flash.log" >nul
if not errorlevel 1 (
    echo  [诊断] 目标芯片无响应
    goto hint_target
)

if !RETRY! LSS 3 (
    echo  [重试] 链路抖动，2 秒后再试 ...
    timeout /t 2 /nobreak >nul
    goto attempt
)

echo  FLASH FAILED，完整日志：%TEMP%\cc_flash.log
type "%TEMP%\cc_flash.log"
goto end

:hint_target
echo.
echo  ================ 请这样处理 ================
echo   1. 拔掉串口线（只留 SWD 四根：3V3 GND SWCLK SWDIO）
echo   2. 板子断电 10 秒，再上电
echo   3. 确认板子自己的电源（USB 或 24V）接着，量 SWD 1-2 脚应有 3.3V
echo   4. 按一下板子的 RESET 键
echo  ============================================
goto end

:hint_dap
echo.
echo  ================ 请这样处理 ================
echo   1. 把无线 DAP 从电脑拔下，等 5 秒再插
echo   2. 确认设备管理器里出现 "Horco CMSIS-DAP"
echo   3. 不要同时插串口线和 SWD 线
echo  ============================================

:end
echo.
pause
