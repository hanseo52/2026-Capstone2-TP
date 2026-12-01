function fixed = TP_auto_rosfix()
%TP_AUTO_ROSFIX  ROS 2 서버를 못 띄우는 MATLAB 을 고친다 — 표준 출력·오류 핸들이 죽어 있을 때만
%
%   증상
%     ros2('topic','list') · ros2node · Simulink ROS 블록이 모두 이 오류로 멈춤
%       Unable to launch ...\libmwros2server.exe ... CreateProcessW: 매개 변수가 틀립니다 [system:87]
%   원인 (2026-11-26 확인)
%     다른 프로그램(예: MCP 서버)이 MATLAB 을 띄우면서 연결한 표준 출력·오류 파이프가 닫혀
%     있으면, ROS Toolbox 가 서버 프로세스를 만들 때 그 죽은 핸들을 넘기다 Windows 가 거부한다.
%     바탕화면 아이콘으로 띄운 MATLAB 은 핸들이 멀쩡해서 이 일이 없다.
%     (2026-12-01) 핸들이 살아 있어도 자식이 물려받을 수 없는(상속 표시 없음) 파일이면 같은 오류가 난다
%   고치는 법
%     죽었거나(GetFileType = 0) 물려줄 수 없는 표준 출력·오류 자리에 상속 가능한 NUL 핸들을 끼운다.
%     이 MATLAB 이 꺼질 때까지 유지된다. 멀쩡한 MATLAB 에서는 아무것도 바꾸지 않는다.
%   Windows API 는 .NET 으로 C# 몇 줄을 그 자리에서 컴파일해 부른다 (C 컴파일러 없이)
fixed = false;
if ~ispc, return; end
try
    load_helper();
catch e
    warning('TP_auto:rosfix', '표준 핸들 검사를 못 함 (%s)', e.message);
    return
end
nul = 0;
for k = [-11 -12]                                  % STD_OUTPUT · STD_ERROR
    h = TpFix2.StdH.Get(int32(k));
    if TpFix2.StdH.Type(h) == 0 || ~TpFix2.StdH.Inherit(h)   % 죽은 핸들 · 자식이 물려받을 수 없는 핸들
        if nul == 0, nul = TpFix2.StdH.OpenNul(true); end
        TpFix2.StdH.Set(int32(k), nul);
        fixed = true;
    end
end
if fixed
    fprintf('  [rosfix] 표준 출력·오류 핸들이 죽었거나 물려줄 수 없어 NUL 로 바꿨다 — 이제 ROS 2 서버를 띄울 수 있다\n');
end
end

function load_helper()
persistent done
if ~isempty(done), return; end
NET.addAssembly('System');
src = [ ...
'using System; using System.Runtime.InteropServices;' newline ...
'namespace TpFix2 { public static class StdH {' newline ...
'  [DllImport("kernel32.dll")] static extern IntPtr GetStdHandle(int n);' newline ...
'  [DllImport("kernel32.dll")] static extern bool SetStdHandle(int n, IntPtr h);' newline ...
'  [DllImport("kernel32.dll")] static extern int GetFileType(IntPtr h);' newline ...
'  [DllImport("kernel32.dll")] static extern bool SetHandleInformation(IntPtr h, uint m, uint f);' newline ...
'  [DllImport("kernel32.dll")] static extern bool GetHandleInformation(IntPtr h, out uint f);' newline ...
'  public static bool Inherit(long h) { uint f; return GetHandleInformation(new IntPtr(h), out f) && (f & 1) != 0; }' newline ...
'  [DllImport("kernel32.dll", CharSet=CharSet.Unicode)] static extern IntPtr CreateFileW(string n, uint a, uint s, IntPtr sa, uint d, uint f, IntPtr t);' newline ...
'  public static long Get(int n) { return GetStdHandle(n).ToInt64(); }' newline ...
'  public static int Type(long h) { return GetFileType(new IntPtr(h)); }' newline ...
'  public static long OpenNul(bool write) {' newline ...
'    IntPtr h = CreateFileW("NUL", write ? 0x40000000u : 0x80000000u, 3, IntPtr.Zero, 3, 0, IntPtr.Zero);' newline ...
'    SetHandleInformation(h, 1, 1); return h.ToInt64(); }' newline ...      % 자식 프로세스가 물려받게
'  public static bool Set(int n, long h) { return SetStdHandle(n, new IntPtr(h)); }' newline ...
'}}'];
try
    TpFix2.StdH.Get(int32(-11));                   % 이미 올라와 있음 (앞선 실행)
catch
    p = Microsoft.CSharp.CSharpCodeProvider();
    o = System.CodeDom.Compiler.CompilerParameters();
    o.GenerateInMemory = false;
    o.OutputAssembly = fullfile(tempdir, sprintf('tp_rosfix_%d_%d.dll', feature('getpid'), randi(1e6)));
    arr = NET.createArray('System.String', 1);  arr(1) = src;
    r = p.CompileAssemblyFromSource(o, arr);
    if r.Errors.Count > 0, error('C# 컴파일 실패: %s', char(r.Errors.Item(0).ToString())); end
    NET.addAssembly(char(o.OutputAssembly));
end
done = true;
end
