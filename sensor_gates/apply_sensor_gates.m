function apply_sensor_gates(mdl)
% Modify an unsaved working copy only. Leave the original model and mission intact.
here=fileparts(mfilename('fullpath'));
assert(startsWith(get_param(mdl,'FileName'),tempdir,'IgnoreCase',true),'Use a temporary model copy.');
if endsWith(mdl,'_vrx')
    set_param([mdl '/SubGate'],'topic','/tp/sensed_gate');
else
    % Offline sensor fixture only. The world emulator, not guidance, owns buoy poses.
    fk=sfroot().find('-isa','Stateflow.EMChart','Path',[mdl '/FakeGate']);
    fk.Script=fileread(fullfile(here,'sensor_fixture.m'));
end
fuse=sfroot().find('-isa','Stateflow.EMChart','Path',[mdl '/GateFuse']);
assert(numel(fuse)==1);
fuse.Script=fileread(fullfile(here,'sensor_fuse.m'));
allCharts=sfroot().find('-isa','Stateflow.Chart');
ch=allCharts(arrayfun(@(c) startsWith(c.Path,[mdl '/']) && endsWith(c.Path,'/MissionFSM'),allCharts));
assert(numel(ch)==1);
st=ch.find('-isa','Stateflow.State','Name','Gate');
fn=ch.find('-isa','Stateflow.EMFunction','Name','gateTarget');
assert(numel(st)==1 && numel(fn)==1);
st.LabelString=sprintf('Gate\nen: go(1); p1 = p0; gateTarget();\ndu: gateTarget();');
fn.Script=fileread(fullfile(here,'gateTarget.m'));
tr=ch.find('-isa','Stateflow.Transition'); changes=0;
for k=1:numel(tr)
    s=tr(k).LabelString;
    if contains(s,'gi < 6 && passedPt(1.5)')
        tr(k).LabelString=sprintf(['[gi < 6 && norm(p1-p0) > 2.5 && passedPt(1.5)]\n' ...
            '{p0 = p1; gi = gi + 1;}']);
        changes=changes+1;
    elseif contains(s,'gi >= 6 && passedPt(1.5)')
        tr(k).LabelString='[gi >= 6 && norm(p1-p0) > 2.5 && passedPt(1.5)]{p0 = p1;}';
        changes=changes+1;
    end
end
assert(changes==2,'Unexpected gate transitions');
for kind={'State','Transition','EMFunction'}
    objects=ch.find('-isa',['Stateflow.' kind{1}]);
    for j=1:numel(objects)
        if strcmp(kind{1},'EMFunction'),txt=objects(j).Script;else,txt=objects(j).LabelString;end
        assert(~contains(txt,'gate_pts') && ~contains(txt,'gate_acc'),'Map reference in mission logic');
    end
end
fprintf('[sensor] Gate mission has no gate_pts or gate_acc references.\n');
end
