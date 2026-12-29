function [Jv, Jw] = arm_jacobian(q)
% Linear (Jv, mm) and angular (Jw) Jacobian for the joint angles q in radians.
    q1 = q(1); q2 = q(2); q3 = q(3);
    reach = 120*cos(q2) + 107*cos(q2 - q3);
    dReach2 = -120*sin(q2) - 107*sin(q2 - q3);
    dReach3 = 107*sin(q2 - q3);
    Jv = [-reach*sin(q1) - 31*cos(q1), dReach2*cos(q1), dReach3*cos(q1), 0;
           reach*cos(q1) - 31*sin(q1), dReach2*sin(q1), dReach3*sin(q1), 0;
           0, reach, -107*cos(q2 - q3), 0];
    % Joint 1 turns about the vertical axis, joints 2 to 4 about one horizontal axis.
    Jw = [0,  sin(q1), -sin(q1), -sin(q1);
          0, -cos(q1),  cos(q1),  cos(q1);
          1,  0,        0,        0];
end
