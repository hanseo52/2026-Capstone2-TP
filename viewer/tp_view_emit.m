function out=tp_view_emit(v)
% 20 Hz display feed. The added fields are Fuse outputs, never inferred votes.
persistent sock addr prm session n rows failed
out=[];
if ischar(v), out=rows(1:n,:); return; end
v=double(v(:)).';
if v(15)<0.5,return;end
if isempty(n)
    rows=zeros(12000,40); n=0; failed=false;
    prm=evalin('base','prm_g(:)''');
    session=char(java.util.UUID.randomUUID());
end
n=n+1; rows(n,:)=v;
try
    if isempty(sock)
        sock=java.net.DatagramSocket(); addr=java.net.InetAddress.getByName('127.0.0.1');
    end
    p=struct('session',session,'seq',n,'params',prm);
    p.rows={v};
    buf=int8(jsonencode(p));
    sock.send(java.net.DatagramPacket(buf,numel(buf),addr,18784));
catch e
    if ~failed,fprintf(2,'[viewer] %s\n',e.message);end
    failed=true;
end
end
