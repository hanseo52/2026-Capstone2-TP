# exp_winmon.ps1 -Out <csv> -Stop <file> — 5 초마다 Windows 쪽 부하 : 전체 CPU% · MATLAB CPU% · MATLAB 메모리 · 사용 가능 메모리 · GPU 3D 사용률
param([string]$Out, [string]$Stop)
[IO.File]::WriteAllText($Out, "epoch,cpu_total,cpu_matlab,mem_matlab_mb,mem_avail_mb,gpu3d`r`n")
$n = [Environment]::ProcessorCount
$prev = (Get-Process MATLAB -ErrorAction SilentlyContinue | Measure-Object CPU -Sum).Sum; $tp = Get-Date
while (-not (Test-Path -LiteralPath $Stop)) {
    Start-Sleep -Seconds 5
    try {
        $c = Get-Counter '\Processor(_Total)\% Processor Time','\Memory\Available MBytes' -ErrorAction Stop
        $tot = [math]::Round($c.CounterSamples[0].CookedValue, 1); $av = [math]::Round($c.CounterSamples[1].CookedValue)
    } catch { $tot = 'NaN'; $av = 'NaN' }
    try { $g = (Get-Counter '\GPU Engine(*engtype_3D)\Utilization Percentage' -ErrorAction Stop).CounterSamples | Measure-Object CookedValue -Sum; $gpu = [math]::Round($g.Sum, 1) } catch { $gpu = 'NaN' }
    $p = Get-Process MATLAB -ErrorAction SilentlyContinue
    $now = Get-Date; $cpu = ($p | Measure-Object CPU -Sum).Sum
    $mc = if ($prev -ne $null) { [math]::Round(100 * ($cpu - $prev) / ($now - $tp).TotalSeconds / $n, 1) } else { 'NaN' }
    $prev = $cpu; $tp = $now
    $mm = [math]::Round((($p | Measure-Object WorkingSet64 -Sum).Sum) / 1MB)
    $ep = [math]::Round(([DateTimeOffset]$now).ToUnixTimeMilliseconds() / 1000.0, 3)
    [IO.File]::AppendAllText($Out, "$ep,$tot,$mc,$mm,$av,$gpu`r`n")
}
