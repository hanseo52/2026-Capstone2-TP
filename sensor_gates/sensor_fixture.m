function g=sensor_fixture(x,y,psi,valid)
%#codegen
% Offline test world only. The sensor reports body-relative positions.
g=zeros(8,1);
if valid<.5,return;end
scene=[-26 .3; -20.5 2.1; -15 2.9; -9.5 .35; -4 -2.4; 1.5 -2.9];
c=cos(psi);s=sin(psi);
for i=1:6
    dn=scene(i,1)-x; de=scene(i,2)-y;
    if dn>=2 && dn<20
        f=c*dn+s*de; b=-s*dn+c*de;
        g=[1;f;b;f+s*4.5;b+c*4.5;f-s*4.5;b-c*4.5;9];
        return;
    end
end
end
