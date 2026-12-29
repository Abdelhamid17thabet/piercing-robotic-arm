function X = forward_kinematics(q)
% Position of the tip [x; y; z] in mm for the joint angles q in radians.
% Joint 4 only turns the tool, so it does not appear in the position.
    q1 = q(1); q2 = q(2); q3 = q(3);
    reach = 120*cos(q2) + 107*cos(q2 - q3);
    X = [reach*cos(q1) - 31*sin(q1);
         reach*sin(q1) + 31*cos(q1);
         97 + 120*sin(q2) + 107*sin(q2 - q3)];
end
