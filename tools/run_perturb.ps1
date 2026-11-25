# 参数摄动实验：把摆杆质量/长度改掉，看控制器还稳不稳
# 用法： .\run_perturb.ps1 -Controller lqr_controller
param(
    [string]$Controller = "lqr_controller"
)

$ErrorActionPreference = "Continue"
$root = "D:\stm32\webots_pendulum"
$src = Join-Path $root "worlds\cart_pole.wbt"
$exe = "D:\Webots\Webots\msys64\mingw64\bin\webots.exe"

$prefix = if ($Controller -like "*lqr*") { "lqi" } else { "pid" }

# 摄动方案：摆杆质量 0.2 kg 标称，改 ±30%；长度 0.5 m 标称，改 ±20%
$cases = @(
    @{ name = "mass_low";  mass = "0.14"; len = "0.5";  desc = "摆杆质量 -30%" },
    @{ name = "mass_high"; mass = "0.26"; len = "0.5";  desc = "摆杆质量 +30%" },
    @{ name = "len_short"; mass = "0.2";  len = "0.4";  desc = "摆杆长度 -20%" },
    @{ name = "len_long";  mass = "0.2";  len = "0.6";  desc = "摆杆长度 +20%" }
)

$env:PATH = "C:\Users\Lenovo\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python;" + $env:PATH
$env:PYTHONPATH = "D:\Webots\Webots\lib\controller\python"

foreach ($c in $cases) {
    $wpath = Join-Path $root ("worlds\perturb_" + $c.name + ".wbt")
    $content = [System.IO.File]::ReadAllText($src, [System.Text.Encoding]::UTF8)

    # 改摆杆质量（pole 的 Physics mass 0.2）
    $content = [regex]::Replace($content, "mass 0\.2(\s*\n\s*density -1\s*\n\s*\}\s*\n\s*\}\s*\n\s*\}\s*\n\s*\}\s*\n\s*boundingObject)", "mass $($c.mass)`$1", 1)

    # 更稳的做法：直接按"pole Solid 里的 mass"替换（找 DEF POLE 之后的第一处 mass 0.2）
    $idx = $content.IndexOf("endPoint DEF POLE Solid")
    if ($idx -gt 0) {
        $head = $content.Substring(0, $idx)
        $tail = $content.Substring($idx)
        $tail = [regex]::Replace($tail, "mass [\d.]+", "mass $($c.mass)", 1)
        $content = $head + $tail
    }

    # 改摆杆长度：几何 Box 的 z 尺寸和碰撞体、以及顶部配重位置
    $L = [double]$c.len
    $content = [regex]::Replace($content, "Box \{ size 0\.018 0\.018 0\.5 \}", ("Box { size 0.018 0.018 " + $L + " }"))
    $content = [regex]::Replace($content, "translation 0 0 0\.25", ("translation 0 0 " + ($L/2)))
    $content = [regex]::Replace($content, "translation 0 0 0\.5(\s*\n\s*children)", ("translation 0 0 " + $L + '$1'))
    $content = [regex]::Replace($content, "translation 0 0 0\.28", ("translation 0 0 " + ($L/2 + 0.03)))
    $content = [regex]::Replace($content, "Box \{ size 0\.018 0\.018 0\.44 \}", ("Box { size 0.018 0.018 " + ($L - 0.06) + " }"))

    # 控制器与场景
    $content = [regex]::Replace($content, 'controller "[^"]*"', "controller `"$Controller`"")
    $content = [regex]::Replace($content, 'controllerArgs \[[^\]]*\]', 'controllerArgs [ "step", "0.5" ]')

    [System.IO.File]::WriteAllText($wpath, $content, (New-Object System.Text.UTF8Encoding($false)))

    $csv = Join-Path $root ("results\" + $prefix + "_perturb_" + $c.name + ".csv")
    if (Test-Path $csv) { Remove-Item $csv -Force }

    Get-Process | Where-Object { $_.ProcessName -match 'webots' } | ForEach-Object { Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue }
    Start-Sleep -Seconds 2

    $log = Join-Path $env:TEMP "wb_pert.log"
    $proc = Start-Process -FilePath $exe -ArgumentList @("--batch", "--mode=fast", "--stdout", "--minimize", $wpath) -PassThru -RedirectStandardOutput $log -RedirectStandardError (Join-Path $env:TEMP "wb_pert.err") -NoNewWindow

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
        "OK   $($c.desc)  ->  $(Split-Path $csv -Leaf)  ($n 行)"
    } else {
        "FAIL $($c.desc)"
    }
}
