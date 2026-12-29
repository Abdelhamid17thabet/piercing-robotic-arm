% Sends the four movements to the Arduino. Run plan_trajectories first.
port = "COM8";        % change to the port of your Arduino
startDelay = 25;      % seconds to wait for the first robot
pauseBetween = 2;     % seconds between two movements

load('trajectories.mat', 'trajectories', 'Ts');
arduino = serialport(port, 9600);
pause(startDelay);
for k = 1:numel(trajectories)
    angles = min(max(round(trajectories{k}), 0), 180);   % servo range
    for i = 1:size(angles, 2)
        write(arduino, angles(:, i)', "uint8");          % one byte for each joint
        pause(Ts);
    end
    pause(pauseBetween);
end
clear arduino
