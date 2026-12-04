# exp_rec_layout2.ps1 — 완주 녹화용 배치 : 가장 큰 모니터에 위 왼쪽 가제보 · 위 오른쪽 GCS · 가운데 아래 rqt(인식 그림)
#   WSLg 창(가제보 · rqt)과 GCS 는 위치만 옮김. 크기는 미리 맞춤 — 가제보 · rqt 는 WSL 쪽 exp_xresize.py (Windows 쪽에서 바꾸면 화면이 멈춤),
#   GCS 는 MATLAB 에서 OuterPosition. rqt 는 가제보 창 바로 아래 · 가로 가운데. 마지막 줄 "AREA x y w h" = 녹화할 영역
Add-Type -AssemblyName System.Windows.Forms
Add-Type @"
using System; using System.Runtime.InteropServices; using System.Text;
public class W3 {
  public delegate bool EnumProc(IntPtr h, IntPtr p);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L, T, R, B; }
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr p);
  [DllImport("user32.dll", CharSet=CharSet.Unicode)] public static extern int GetWindowText(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr a, int x, int y, int cx, int cy, uint f);
}
"@
$wins = @{}
$cb = [W3+EnumProc]{ param($h, $p) if ([W3]::IsWindowVisible($h)) { $sb = New-Object Text.StringBuilder 256; [void][W3]::GetWindowText($h, $sb, 256); $t = $sb.ToString(); if ($t) { $wins[$h] = $t } }; return $true }
[void][W3]::EnumWindows($cb, [IntPtr]::Zero)
function Find-Win($pat) { ($wins.GetEnumerator() | Where-Object { $_.Value -match $pat } | Select-Object -First 1).Key }
function Get-Rect($h) { $r = New-Object W3+RECT; [void][W3]::GetWindowRect($h, [ref]$r); $r }
$scr = [Windows.Forms.Screen]::AllScreens | Sort-Object { $_.Bounds.Width * $_.Bounds.Height } -Descending | Select-Object -First 1
$b = $scr.WorkingArea
$TOP = [IntPtr](-1)
$g = Find-Win '^Gazebo Sim';  $c = Find-Win 'GCS';  $q = Find-Win 'rqt_image_view'
if ($g) { [void][W3]::SetWindowPos($g, $TOP, $b.X, $b.Y, 0, 0, 0x0041); "OK 가제보" } else { "MISS 가제보" }
if ($c) { $rc = Get-Rect $c; [void][W3]::SetWindowPos($c, $TOP, $b.X + $b.Width - ($rc.R - $rc.L), $b.Y, 0, 0, 0x0041); "OK GCS" } else { "MISS GCS" }
if ($q -and $g) {
  $rg = Get-Rect $g;  $rq = Get-Rect $q
  [void][W3]::SetWindowPos($q, $TOP, $b.X + [int](($b.Width - ($rq.R - $rq.L)) / 2), $rg.B, 0, 0, 0x0041); "OK rqt"
} else { "MISS rqt" }
foreach ($h in @($g, $c, $q)) { if ($h) { $r = Get-Rect $h; "  $($wins[$h]) : $($r.L),$($r.T) ~ $($r.R),$($r.B)" } }
"AREA $($b.X) $($b.Y) $($b.Width - ($b.Width % 2)) $($b.Height - ($b.Height % 2))"
