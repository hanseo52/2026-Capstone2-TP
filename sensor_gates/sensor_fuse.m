function [gate_w,gate_ok]=sensor_fuse(x,y,psi,gn,gd,prm)
%#codegen
% Only a cluster of consistent relative measurements can seed a target.
persistent center age count
if isempty(count)
    center=zeros(2,1); age=100; count=0;
end
age=age+prm(3);
if gn>.5 && numel(gd)>=8 && gd(1)>.5 && abs(gd(8)-9)<1.5
    f=gd(2); s=gd(3);
    q=[x+cos(psi)*f-sin(psi)*s; y+sin(psi)*f+cos(psi)*s];
    if age>1 || norm(q-center)>1.4
        center=q; count=1;
    else
        center=(1-prm(2))*center+prm(2)*q;
        count=count+1;
    end
    age=0;
end
gate_w=center;
gate_ok=double(age<.75 && count>=3);
end
