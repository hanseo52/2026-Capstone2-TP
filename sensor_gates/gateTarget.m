function gateTarget()
% p0 = measured launch point or previous observed midpoint.
% p1 = p0 denotes waiting. Do not advance from a missing detection.
if norm(p1-p0)<2.5
    gmode=4; spd=0;
    step=norm(gate_w-p0);
    if gate_ok>0.5 && step>2.8 && step<9.8
        p1=gate_w;
        gmode=0; spd=v_gate;
    end
elseif gate_ok>0.5 && norm(gate_w-p1)<1.25
    % The next pair can appear before we cross. Keep the current lock.
    p1=gate_w;
end
end
