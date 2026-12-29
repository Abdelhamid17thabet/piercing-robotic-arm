% Calculates the four movements and saves the servo angles in trajectories.mat
Tf = 2;     % seconds for each movement
Ts = 0.1;   % seconds between two points

above   = [164.6482; 31; 223.7871];   % above the part (mm)
pierced = [164.6482; 31; 100];        % piercing point (mm)
rest    = [-31; 107; 212];            % rest position (mm)

guess = [0; 0.698132; 0.523599; 0.785398];
qStraight = [0; 0; 0; 0];
qAbove    = inverse_kinematics(above, guess);
qPierced  = inverse_kinematics(pierced, guess);
% Start near the rest position. The first guess above leads to a solution
% with several whole turns, which the servos cannot follow.
qRest     = inverse_kinematics(rest, [pi/2; pi/2; pi/2; pi/4]);

poses = [qStraight, qAbove, qPierced, qAbove, qRest];
servoOffset = [0; 0; 90; 0];  % joint 3 is mounted a quarter turn from the model
trajectories = cell(1, 4);
figure;
for k = 1:4
    [Q, t] = cubic_trajectory(poses(:, k), poses(:, k + 1), Tf, Ts);
    trajectories{k} = rad2deg(Q) + servoOffset;
    subplot(2, 2, k);
    plot(t, trajectories{k}, 'LineWidth', 2);
    grid on;
    title(sprintf('Movement %d', k));
    xlabel('Time (s)');
    ylabel('Servo angle (degrees)');
end
legend('Joint 1', 'Joint 2', 'Joint 3', 'Joint 4');
save('trajectories.mat', 'trajectories', 'Ts');
