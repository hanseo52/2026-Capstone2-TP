# exp_rec_layout.ps1 — 녹화용 창 배치 : 가장 큰 모니터에 가제보(왼쪽) · RViz(오른쪽 위) · rqt(오른쪽 아래) 를 맨 위로 옮김. 크기는 안 바꿈(SWP_NOSIZE) — WSLg 창 크기를 밖에서 바꾸면 가제보 · rqt 가 다시 그리지 않고 멈춤
Add-Type -AssemblyName System.Windows.Forms
Add-Type @"
using System; using System.Runtime.InteropServices; using System.Text;
public class W {
  public delegate bool EnumProc(IntPtr h, IntPtr p);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr p);
  [DllImport("user32.dll", CharSet=CharSet.Unicode)] public static extern int GetWindowText(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr a, int x, int y, int cx, int cy, uint f);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int c);
}
"@
$wins = @{}
$cb = [W+EnumProc]{ param($h, $p) if ([W]::IsWindowVisible($h)) { $sb = New-Object Text.StringBuilder 256; [void][W]::GetWindowText($h, $sb, 256); $t = $sb.ToString(); if ($t) { $wins[$h] = $t } }; return $true }
[void][W]::EnumWindows($cb, [IntPtr]::Zero)
$scr = [Windows.Forms.Screen]::AllScreens | Sort-Object { $_.Bounds.Width * $_.Bounds.Height } -Descending | Select-Object -First 1
$b = $scr.WorkingArea
$hw = [int]($b.Width / 2); $hh = [int]($b.Height / 2)
$want = @(
  @{ pat = '^Gazebo Sim'; x = $b.X; y = $b.Y; w = $hw; h = $b.Height },
  @{ pat = 'RViz'; x = $b.X + $hw; y = $b.Y; w = $b.Width - $hw; h = $hh },
  @{ pat = 'rqt|ImageView|image_view'; x = $b.X + $hw; y = $b.Y + $hh; w = $b.Width - $hw; h = $b.Height - $hh })
$TOP = [IntPtr](-1)
foreach ($q in $want) {
  $h = ($wins.GetEnumerator() | Where-Object { $_.Value -match $q.pat } | Select-Object -First 1).Key
  if ($h) { [void][W]::ShowWindow($h, 9); [void][W]::SetWindowPos($h, $TOP, $q.x, $q.y, $q.w, $q.h, 0x0041); "OK $($q.pat) -> $($wins[$h])" } else { "MISS $($q.pat)" }
}
"AREA $($b.X) $($b.Y) $($b.Width - ($b.Width % 2)) $($b.Height - ($b.Height % 2))"
