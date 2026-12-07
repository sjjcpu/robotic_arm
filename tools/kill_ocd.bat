@echo off
chcp 65001 >nul
rem ============================================================
rem  kill_ocd.bat —— 清理卡住的调试进程
rem
rem  什么时候用：
rem    CLion 烧录/调试报
rem      "Remote communication error. Target disconnected"
rem      "CMSIS-DAP command CMD_INFO failed"
rem      "unable to find a matching CMSIS-DAP device"
rem      "open failed" / "LIBUSB_ERROR_ACCESS"
rem    多半是上一次会话的 openocd 没退干净，占着探针和 3333/4444 端口。
rem
rem  用法：双击，然后回 CLion 重新按 F5。
rem ============================================================
setlocal

echo [1/3] 结束残留进程 ...
taskkill /F /IM openocd.exe            >nul 2>&1 && echo       已结束 openocd
taskkill /F /IM ST-LINK_gdbserver.exe  >nul 2>&1 && echo       已结束 ST-LINK_gdbserver

echo [2/3] 检查端口 3333 / 4444 ...
set "BUSY=0"
for /f "tokens=5" %%P in ('netstat -ano ^| findstr /R /C:":3333 .*LISTENING" /C:":4444 .*LISTENING"') do (
    set "BUSY=1"
    echo       端口被 PID %%P 占用，正在结束 ...
    taskkill /F /PID %%P >nul 2>&1
)
if "%BUSY%"=="0" echo       端口空闲

echo [3/3] 检查探针 ...
powershell -NoProfile -Command "$d = Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | Where-Object { $_.InstanceId -match 'FAED|VID_0483' }; if ($d) { $d | ForEach-Object { Write-Host ('       ' + $_.FriendlyName + '  [' + $_.Status + ']') } } else { Write-Host '       未发现探针！请插好 USB' }"

echo.
echo  完成。回 CLion 重新按 F5。
echo  若仍失败：把探针 USB 拔插一次，再运行本脚本。
echo.
pause
