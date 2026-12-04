# exp_rec_gcswatch.ps1 -Stop <file> — 완주 녹화 중 GCS 창(주행이 시작될 때 MATLAB 이 엶)이 뜨면 맨 위(TOPMOST)로 올림
#   녹화 영역은 검은 배경 창(TOPMOST)이 덮고 있어서, 나중에 뜬 GCS 는 그 아래에 깔림. 위치 · 크기는 MATLAB 이 gcs_outer 로 정함
#   GCS 가 다시 만들어질 수 있으므로 Stop 파일이 생길 때까지 1 초마다 확인
param([string]$Stop)
Add-Type @"
using System; using System.Runtime.InteropServices; using System.Text;
public class W6 {
  public delegate bool EnumProc(IntPtr h, IntPtr p);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr p);
  [DllImport("user32.dll", CharSet=CharSet.Unicode)] public static extern int GetWindowText(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr a, int x, int y, int cx, int cy, uint f);
}
"@
$done = @{}
while (-not (Test-Path -LiteralPath $Stop)) {
  $script:found = @()
  $cb = [W6+EnumProc]{ param($h, $p) if ([W6]::IsWindowVisible($h)) { $sb = New-Object Text.StringBuilder 256; [void][W6]::GetWindowText($h, $sb, 256); if ($sb.ToString() -match 'GCS') { $script:found += $h } }; return $true }
  [void][W6]::EnumWindows($cb, [IntPtr]::Zero)
  foreach ($h in $script:found) { if (-not $done.ContainsKey($h)) { Start-Sleep -Milliseconds 800; [void][W6]::SetWindowPos($h, [IntPtr](-1), 0, 0, 0, 0, 0x0043); $done[$h] = 1 } }
  Start-Sleep -Seconds 1
}
