# ============================================================
#  flash_stlink.ps1 —— CLion 里用的烧录脚本（无 pause，可被 IDE 调用）
#
#  流程：ELF -> BIN -> 全片擦除 -> 烧录 -> 校验 -> 复位
#  退出码：0 成功，1 失败
# ============================================================

$ErrorActionPreference = 'Stop'

$root    = Split-Path -Parent $PSScriptRoot          # 工程根目录
$cp      = 'C:\ST\STM32CubeCLT_1.19.0\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$objcopy = 'C:\ST\STM32CubeCLT_1.19.0\GNU-tools-for-STM32\bin\arm-none-eabi-objcopy.exe'
$elf     = Join-Path $root 'cmake-build-debug\robotic_arm.elf'
$bin     = Join-Path $root 'cmake-build-debug\robotic_arm.bin'

if (-not (Test-Path $cp))      { Write-Host "[ERROR] 找不到 STM32_Programmer_CLI"; exit 1 }
if (-not (Test-Path $elf))     { Write-Host "[ERROR] 找不到 ELF，请先 Build"; exit 1 }

Write-Host "[1/2] ELF -> BIN"
& $objcopy -O binary $elf $bin
if ($LASTEXITCODE -ne 0) { Write-Host "[ERROR] objcopy 失败"; exit 1 }

Write-Host "[2/2] 擦除 + 烧录 + 校验"
$log = Join-Path $env:TEMP 'cc_stlink_flash.log'
& $cp -c port=SWD freq=500 -q -e all -w $bin 0x08000000 -v -rst *> $log

$text = Get-Content $log -Raw -ErrorAction SilentlyContinue

if ($text -match 'Download verified successfully') {
    Write-Host ''
    Write-Host ' FLASH OK'
    exit 0
}

Write-Host ''
Write-Host ' FLASH FAILED'
Write-Host ' ---------------------------------------------'

if ($text -match 'DEV_TARGET_NOT_HALTED') {
    Write-Host ' [诊断] 内核停不下来（芯片锁死）'
    Write-Host '   处理：拉高 BOOT0（P14 短接或 Boot0 焊盘）+ 复位，再重试'
}
elseif ($text -match 'DEV_CONNECT_ERR|Cannot connect|No target') {
    Write-Host ' [诊断] 连不上目标'
    Write-Host '   处理：检查 SWD 四根线（3V3/GND/SWCLK/SWDIO）和板子供电'
}
elseif ($text -match 'No ST-LINK detected') {
    Write-Host ' [诊断] 找不到 ST-Link'
    Write-Host '   处理：关掉 STM32CubeProgrammer GUI / ST-LINK Utility，它们会独占探针'
}
else {
    Get-Content $log | Select-Object -Last 12
}

exit 1
