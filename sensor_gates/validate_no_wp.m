function validate_no_wp()
% Run from the project root after addpath('sensor_gates','viewer').
here=fileparts(which('tp_view_run'));root=fileparts(here);
mdl='TP_auto_offline';assert(~bdIsLoaded(mdl),'Use a fresh session.');work=tempname;mkdir(work); prev=pwd;restore=onCleanup(@()cd(prev));cd(work); addpath(root,here);
copyfile(fullfile(root,[mdl '.slx']),work);addpath(work);
evalin('base','setup;animate=0;plot_after=0;gate_mode=2;dock_tgt=[1 1];wait_cmd=0;gate_pts=999*ones(6,2);');
load_system(fullfile(work,[mdl '.slx']));
cln=onCleanup(@()close_system(mdl,0));
set_param(mdl,'EnablePacing','off');
set_param([mdl '/설정판'],'use_panel','off');
apply_sensor_gates(mdl);
result=sim(Simulink.SimulationInput(mdl).setModelParameter('StopTime','58'));
L=result.log_tp;D=squeeze(L.Data);if size(D,1)~=numel(L.Time), D=D.';end
writematrix(D,fullfile(work,'sensor_test.csv'));
ids=find(D(:,17)==1);
p=D(ids,21:22);
disp(p([true;hypot(diff(p(:,1)),diff(p(:,2)))>2.5],:));
assert(any(D(:,17)==2) && all(abs(p(:))<50),'Gate test failed');
disp('PASS gate test, gate_pts intentionally set to [999 999].');
end
