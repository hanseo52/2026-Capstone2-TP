# exp_rec_backdrop.ps1 -Stop <file> — 녹화 영역(가장 큰 모니터)을 검은 창으로 덮음. 다른 앱 화면이 창 틈으로 찍히지 않게. Stop 파일이 생기면 닫힘
param([string]$Stop)
Add-Type -AssemblyName System.Windows.Forms
$scr = [Windows.Forms.Screen]::AllScreens | Sort-Object { $_.Bounds.Width * $_.Bounds.Height } -Descending | Select-Object -First 1
$f = New-Object Windows.Forms.Form
$f.FormBorderStyle = 'None'; $f.BackColor = [Drawing.Color]::Black; $f.ShowInTaskbar = $false; $f.TopMost = $true
$f.StartPosition = 'Manual'; $f.Bounds = $scr.Bounds; $f.Text = 'exp_rec_backdrop'
$t = New-Object Windows.Forms.Timer; $t.Interval = 1000
$t.Add_Tick({ if (Test-Path -LiteralPath $Stop) { $f.Close() } })
$t.Start()
[Windows.Forms.Application]::Run($f)
