<#
.SYNOPSIS
    把从臂固件里的示教动作导出成 JSON 文件。

.DESCRIPTION
    通过 SWD 读取 teach 模块的帧池（s_pool），生成和网页「载入动作文件」
    兼容的 JSON：
        { "name": "动作A", "period": 20, "frames": [[q1..q8], ...] }

    注意：读取时 CPU 会暂停约 4 秒，电机可能短暂失能（固件会自动恢复）。

.PARAMETER Slot
    动作槽位 0 / 1 / 2，对应界面上的 A / B / C。

.PARAMETER OutFile
    输出文件路径，默认 action_A.json 之类。

.EXAMPLE
    .\dump_action.ps1 -Slot 0 -OutFile D:\action_A.json
#>
param(
    [Parameter(Mandatory = $false)][int]$Slot = 0,
    [Parameter(Mandatory = $false)][string]$OutFile = ''
)

$ErrorActionPreference = 'Stop'

$proj = 'D:\STM32_Project\robotic_arm'
$elf  = "$proj\cmake-build-debug\robotic_arm.elf"
$ocd  = 'C:\Program Files\OpenOCD-20260302-0.12.0\bin\openocd.exe'
$gdb  = 'C:\ST\STM32CubeCLT_1.19.0\GNU-tools-for-STM32\bin\arm-none-eabi-gdb.exe'
$tmp  = Join-Path $env:TEMP 'teach_dump'
New-Item -ItemType Directory -Force -Path $tmp | Out-Null

if (-not $OutFile) { $OutFile = Join-Path (Get-Location) ("action_" + [char](65 + $Slot) + ".json") }

# 1) 启动调试服务器
Get-Process openocd -ErrorAction SilentlyContinue | ForEach-Object { Stop-Process -Id $_.Id -Force }
Start-Sleep -Seconds 4
$ocdProc = Start-Process -FilePath $ocd -ArgumentList '-f', "$proj\daplink\dap-h7.cfg" -WindowStyle Hidden -PassThru
Start-Sleep -Seconds 6

# 2) 读帧数、帧间隔、帧池
$gdbScript = @"
set pagination off
set confirm off
target extended-remote localhost:3333
p s_frames[$Slot]
p s_period[$Slot]
p *s_pool[$Slot]@500
monitor resume
detach
quit
"@
$gdbFile = Join-Path $tmp 'dump.gdb'
Set-Content -Path $gdbFile -Value $gdbScript -Encoding ASCII

$log = Join-Path $tmp 'dump.log'
& $gdb -q -batch -x $gdbFile $elf *> $log
Stop-Process -Id $ocdProc.Id -Force -ErrorAction SilentlyContinue
Get-Process openocd -ErrorAction SilentlyContinue | ForEach-Object { Stop-Process -Id $_.Id -Force }

# 3) 解析
$lines = Get-Content $log
$frames = [int](($lines | Where-Object { $_ -match '^\$1 = ' }) -replace '^\$1 = ', '')
$period = [int](($lines | Where-Object { $_ -match '^\$2 = ' }) -replace '^\$2 = ', '')
$poolLine = $lines | Where-Object { $_ -match '^\$3 = ' }

if (-not $poolLine) { throw '读取失败（调试器没连上？拔插 DAP 再试）' }

$rows = [regex]::Matches($poolLine, '\{([^{}]+)\}')
$out = [System.Collections.Generic.List[object]]::new()
$limit = [Math]::Min($frames, $rows.Count)

for ($i = 0; $i -lt $limit; $i++) {
    $vals = $rows[$i].Groups[1].Value -split ','
    $frame = @()
    foreach ($v in $vals[0..7]) { $frame += [Math]::Round(([double]$v.Trim()) / 10000.0, 4) }
    $out.Add($frame)
}

$obj = [ordered]@{ name = ('动作' + [char](65 + $Slot)); period = $period; frames = $out }
$json = $obj | ConvertTo-Json -Depth 5 -Compress:$false
Set-Content -Path $OutFile -Value $json -Encoding UTF8

Write-Host ("导出完成：$OutFile")
Write-Host ("  槽位 {0}（{1}），{2} 帧，{3} ms/帧，约 {4:N1} 秒" -f
    $Slot, [char](65 + $Slot), $out.Count, $period, ($out.Count * $period / 1000))
