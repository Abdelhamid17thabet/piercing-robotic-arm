% Checks position, inverse position and velocity with all joints at 90 degrees.
q = deg2rad([90; 90; 90; 90]);
disp('Position (mm), expected -31, 107, 217:');
disp(forward_kinematics(q)');

disp('Joint angles for that position (degrees), expected 90 for joints 1 to 3:');
disp(rad2deg(inverse_kinematics([-31; 107; 217], deg2rad([70; 70; 70; 90])))');

[Jv, Jw] = arm_jacobian(q);
q_dot = [1; 1; 1; 1];
disp('Linear velocity (mm/s), expected -107, -151, 0:');
disp((Jv * q_dot)');
disp('Angular velocity (rad/s), expected -1, 0, 1:');
disp((Jw * q_dot)');
disp('Joint speeds calculated back (rad/s), expected 1, 1, 1, 1:');
disp((pinv([Jv; Jw]) * [Jv * q_dot; Jw * q_dot])');
