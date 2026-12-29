function [Q, t] = cubic_trajectory(q0, qf, Tf, Ts)
% Joint angles from q0 to qf in Tf seconds, starting and stopping at zero speed.
% One row for each joint, one column for each time step of Ts seconds.
    t = 0:Ts:Tf;
    Q = q0 + 3*(qf - q0)/Tf^2 .* t.^2 - 2*(qf - q0)/Tf^3 .* t.^3;
end
