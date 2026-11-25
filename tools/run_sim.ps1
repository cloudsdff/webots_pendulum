# 批量跑仿真：切换 controller 和 scenario，无头运行，收集 CSV
param(
    [string]$Controller = "lqr_controller",
    [string]$Scenario = "step",
    [string]$Target = "0.5",
    [string]$OutSuffix = ""
)

$ErrorActionPreference = "Continue"
$root = "D:\stm32\webots_pendulum"
$world = Join-Path $root "worlds\cart_pole.wbt"
$exe = "D:\Webots\Webots\msys64\mingw64\bin\webots.exe"

$prefix = if ($Controller -like "*lqr*") { "lqi" } else { "pid" }
$csvName = "${prefix}_${Scenario}${OutSuffix}.csv"
$csv = Join-Path $root "results\$csvName"

$content = [System.IO.File]::ReadAllText($world, [System.Text.Encoding]::UTF8)
$content = [regex]::Replace($content, 'controller "[^"]*"', "controller `"$Controller`"")
$content = [regex]::Replace($content, 'controllerArgs \[[^\]]*\]', "controllerArgs [ `"$Scenario`", `"$Target`" ]")
[System.IO.File]::WriteAllText($world, $content, (New-Object System.Text.UTF8Encoding($false)))

if (Test-Path $csv) { Remove-Item $csv -Force }

$env:PATH = "C:\Users\Lenovo\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python;" + $env:PATH
$env:PYTHONPATH = "D:\Webots\Webots\lib\controller\python"

Get-Process | Where-Object { $_.ProcessName -match 'webots' } | ForEach-Object { Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue }
Start-Sleep -Seconds 2

$log = Join-Path $env:TEMP "wb_batch.log"
$proc = Start-Process -FilePath $exe -ArgumentList @("--batch", "--mode=fast", "--stdout", "--minimize", $world) -PassThru -RedirectStandardOutput $log -RedirectStandardError (Join-Path $env:TEMP "wb_batch.err") -NoNewWindow

$deadline = (Get-Date).AddSeconds(100)
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Seconds 3
    if ((Test-Path $csv) -and ((Get-Item $csv).Length -gt 20000)) {
        $a = (Get-Item $csv).Length
        Start-Sleep -Seconds 3
        if ($a -eq (Get-Item $csv).Length) { break }
    }
}
if (-not $proc.HasExited) { Stop-Process -Id $proc.Id -Force -ErrorAction SilentlyContinue }

if (Test-Path $csv) {
    $n = (Get-Content $csv | Measure-Object).Count
    "OK   $Controller / $Scenario -> $csvName  ($n 行)"
} else {
    "FAIL $Controller / $Scenario"
    if (Test-Path $log) { Get-Content $log -Encoding UTF8 | Select-Object -Last 10 | ForEach-Object { "   " + $_ } }
}
