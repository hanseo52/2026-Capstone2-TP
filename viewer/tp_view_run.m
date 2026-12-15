function [csv,D]=tp_view_run(mode,sensed)
% Run only in a fresh session. A monitor reads the original model's global
% signals in memory. The original controller and log_tp bus stay unchanged.
if nargin==0, mode='vrx'; end
if nargin<2, sensed=false; end
assert(any(strcmp(mode,{'offline','vrx'})));
here=fileparts(mfilename('fullpath')); root=fileparts(here);
mdl=['TP_auto_' mode];
assert(~bdIsLoaded(mdl),'Please use a new MATLAB session for the viewer.');
work=tempname; mkdir(work); prev=pwd; resetDir=onCleanup(@()cd(prev));
addpath(root,here); cd(work);
copyfile(fullfile(root,[mdl '.slx']),work);
addpath(work);
evalin('base','setup; animate=0; plot_after=0; gate_mode=2; dock_tgt=[3 3];');
if sensed
    assert(strcmp(mode,'vrx'));
    addpath(fullfile(root,'sensor_gates'));
    evalin('base','dock_tgt=[1 1]; wait_cmd=0;');
    assert(evalin('base',['gate_mode==2 && avoid_mode==1 && avoid_alg==0 && percep_mode==0 && ' ...
        'search_mode==0 && llm_mode==0 && dock_skip==0 && start_at==0']),'Check setup.m defaults.');
end
if strcmp(mode,'vrx')
    assert(strcmpi(getenv('TP_VIEW_PREFS'),prefdir),'Start via live.cmd for a private ROS profile.');
    prof=getpref('ROS_Toolbox','ROS_NetworkAddress_Profiles');
    prof{1}.DomainID=cast(83,'like',prof{1}.DomainID);
    setpref('ROS_Toolbox','ROS_NetworkAddress_Profiles',prof);
    evalin('base','animate=1; ros_domain_id=''83''; gz_partition=''hsv83'';');
    TP_auto_rosfix(); setenv('ROS_DOMAIN_ID','83');
    required={'/tp/placard','/tp/ranges','/tp/buoy','/wamv/sensors/gps/gps/fix','/wamv/sensors/position/ground_truth_odometry'};
    if sensed,required{end+1}='/tp/sensed_gate';end
    for j=1:90
        if all(ismember(required,ros2('topic','list'))),break;end
        if j==90, error('Missing ROS 2 topics. Check run_all.sh on domain 83.'); end
        pause(1);
    end
end
load_system(fullfile(work,[mdl '.slx']));
closeModel=onCleanup(@()close_system(mdl,0));
set_param([mdl '/설정판'],'use_panel','off');
if sensed,apply_sensor_gates(mdl);end
% Tee only the display path. bus_tp still receives Hold/1 unchanged.
ss=[mdl '/GCS'];
add_block('simulink/Signal Routing/Mux',[ss '/ViewMux'],'Inputs','5','Position',[650 950 655 1100]);
delete_line(ss,'Hold/1','GcsFcn/1');
add_line(ss,'Hold/1','ViewMux/1','autorouting','on');
tags={'bay_col','bay_shp','bay_n','buoy_col'};
for i=1:numel(tags)
    name=['See_' tags{i}];
    add_block('simulink/Signal Routing/From',[ss '/' name],'GotoTag',tags{i},'Position',[480 960+i*40 570 980+i*40]);
    add_line(ss,[name '/1'],sprintf('ViewMux/%d',i+1),'autorouting','on');
end
add_line(ss,'ViewMux/1','GcsFcn/1','autorouting','on');
c=sfroot().find('-isa','Stateflow.EMChart','Path',[ss '/GcsFcn']);
assert(numel(c)==1);
c.Script=sprintf(['function ok=GcsFcn(bus)\n%%#codegen\n' ...
    'coder.extrinsic(''TP_auto_gcs'',''tp_view_emit'');\nok=1;\nTP_auto_gcs(bus(1:30));\ntp_view_emit(bus);\nend']);
clear tp_view_emit
if strcmp(mode,'vrx') && strcmp(getenv('TP_EXP_RECORD'),'1')
    evalin('base','s0=get(0,''ScreenSize''); gcs_outer=[s0(3)-1280+1,s0(4)-930+1,1280,930];');
end
fprintf('[viewer] Starting %s\n',mdl);
result=sim(Simulink.SimulationInput(mdl));
data=tp_view_emit('get');
if isempty(data),error('No valid data.');end
names='x_n,y_n,psi,u,v,r,FL,FR,FB,X,Y,N,x_true,y_true,valid,t,sf_mode,psi_cmd,u_cmd,v_cmd,x_cmd,y_cmd,gmode,dock_e,odir,turns,bcol,oa,tgt_col,tgt_shp,bay_c1,bay_c2,bay_c3,bay_s1,bay_s2,bay_s3,bay_n1,bay_n2,bay_n3,buoy_obs';
folder=fullfile(fileparts(root),'TP_auto_viewer_logs');
if strcmp(mode,'offline'),folder=work;end
if ~isfolder(folder),mkdir(folder);end
prefix='viewer_'; if sensed,prefix='sensed_';end
csv=fullfile(folder,[prefix mode '_' datestr(now,'yyyymmdd_HHMMSS') '.csv']);
writetable(array2table(data,'VariableNames',strsplit(names,',')),csv);
L=result.log_tp; D=squeeze(L.Data);if size(D,1)~=numel(L.Time), D=D.';end
D=D(D(:,15)>.5,:);
fprintf('[viewer] %d rows, last mode %g. CSV %s\n',size(data,1),data(end,17),csv);
assert(isequaln(data(:,1:30),D),'Viewer and log_tp differ');
fprintf('[viewer] original log_tp matches all 30 fields.\n');
clear tp_view_emit
end
