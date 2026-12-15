function test_skip_vfh()
% Run from the repository root with addpath('tools'); test_skip_vfh
% Exercise the standalone guidance and offline sensor. No VRX or ROS needed.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
setup;
p=prm_g;
% A closed scan must stop motion. A fresh clear scan must restore it.
blocked=ones(72,1); free=40*blocked;
[~,speed]=command(5,blocked,p);
assert(speed==0);
[~,speed]=command(5,free,p);
assert(abs(speed-1.5)<1e-6);
% Skipping a buoy must always use VFH, even if the obstacle task uses arcs.
front=free;front(37)=6;
[h,speed]=command(5,front,p);
assert(abs(h)>=pi/6-1e-8 && speed>0 && speed<1.5);
p(17)=1;
[h2,s2]=command(5,front,p);
assert(abs(h2-h)<1e-8 && abs(s2-speed)<1e-8);
% Normal LOS keeps the reference. Normal VFH keeps its original fallback.
[~,speed]=command(0,front,prm_g);assert(abs(speed-1.5)<1e-6);
[~,speed]=command(3,blocked,prm_g);assert(abs(speed-0.375)<1e-6);
% Each search cylinder is 0.6 m in radius. Check its front surface.
for i=1:3
    [~,~,scan]=TP_auto_FakePercep(buoy_pts(i,1)-6,buoy_pts(i,2),0,1);
    assert(abs(scan(37)-5.4)<1e-6);
end
disp('PASS skip VFH, stop/resume, ordinary guidance, search buoy scans');
end

function [heading,speed]=command(mode,ranges,p)
[heading,speed]=TP_auto_Guidance(mode,[0;0],[10;0],0,1.5,[0;0],1,0,0,0,ranges,p,[0;0]);
end
