@echo off
setlocal
cd /d "%~dp0.."
if not exist build\host mkdir build\host
cl /nologo /utf-8 /std:c11 /W3 /D_CRT_SECURE_NO_WARNINGS /Itests/stubs /Iapplication /Ibsp/can /Ibsp/uart /Ibsp/LED /Idevice/joint /Idevice/motor /Idevice/serial_cmd /Idevice/slave_link /Idevice/telemetry /Fo:build\host\ /Fe:build\host\guard_test.exe tests\guard_test.c application\arm_control.c application\global_data.c device\joint\joint.c device\motor\motor.c device\serial_cmd\serial_cmd.c device\slave_link\slave_link.c || exit /b 1
build\host\guard_test.exe
