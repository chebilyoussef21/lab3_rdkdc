%This script will control the UR5(e) to move through a predefined sequence of at least 4 distinct joint configurations.
cd('/home/youssef-chebil/Documents/MATLAB/Lab1')

addpath('/home/youssef-chebil/rdkdc_ws/src/rdkdc/ur5e_interface/');

%Send desired robot joint configuration to the robot
%ur5e.move_joints(theta, time_interval);
%robot will move accordingly after command is sent
%example
%ur5e.move_joints(ur5e.home,10)

%Initialize an object to interface with UR5e via ROS2 Jazzy
ur5e = ur5_interface();
pause(2);

% Four joint configurations (angles in degrees)
% Each column represents one configuration
configurations_deg = [
    0,   20,   40,   0;
    -90,  -70,  -60, -90;
    0,   20,   40,  20;
    -90,  -80,  -60, -90;
    0,   15,   30,   0;
    0,    0,   20,   0
    ];

% Convert all angles to radians
configurations = deg2rad(configurations_deg);

% Movement duration
time_interval = 10;

% Execute movements
for i = 1:size(configurations, 2)

    config = configurations(:, i);

    % Read current joint angles
    current = ur5e.get_current_joints();

    % Calculate required joint velocities
    required_velocity = abs(config - current) / time_interval;

    % Check speed limit
    if max(required_velocity) > ur5e.speed_limit
        warning('Configuration %d exceeds speed limit. Skipping.', i);
        continue;
    end

    % Send movement command
    fprintf('Moving to configuration %d...\n', i);

    ur5e.move_joints(config, time_interval);

    % Wait for movement to finish
    pause(time_interval + 1);

    % Read actual joint angles
    actual = ur5e.get_current_joints();

    fprintf('Configuration %d completed.\n', i);
    disp(rad2deg(actual)');

end

theta = ur5e.get_current_joints();

disp('Final joint angles (degrees):');
disp(rad2deg(theta)');
