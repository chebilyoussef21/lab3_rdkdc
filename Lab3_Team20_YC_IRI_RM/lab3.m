%lab3.m 
% Lab 3 - Testing and Validation

% we will run all our test functions we created in the other files here
%we wrapped each function that calls ur5_interface() with a try catch exception handler such that we
%make sure u5_interface() error doesn't stop program (or at least it needs
%to do it 3 times to stop program -> this prevents random timing issues we
%think because ur5 node not running issue happens a lot even if it works at
%the next attempt

clear;
clc;
close all;

%% Forward Kinematics
disp("Testing fwd kins");
for i = 1:3
    try
        check_fwd_kins;
        break
    catch ME
        fprintf('\nAttempt %d failed:\n', i);
        fprintf('%s\n', ME.message);

        if i == 3
            rethrow(ME);
        end

        pause(1);
    end
end
disp("Done testing fwd kins");

%% Body Jacobian
disp("Testing body jacobian");
check_body_jacobian;
disp("Done testing body jacobian");

%% Manipulability
disp("Testing manipulability");
check_manipulability;
disp("Done testing manipulability");

%% Twist Extraction
disp("Testing Twist Extraction");
check_getXi;
disp("Done testing Twist Extraction");

%% Resolved Rate Control
disp("Testing Resolved Rate Control");
for i = 1:3
    try
        check_urRRcontrol;
        break
    catch ME
        fprintf('\nAttempt %d failed:\n', i);
        fprintf('%s\n', ME.message);

        if i == 3
            rethrow(ME);
        end

        pause(1);
    end
end
disp("Done testing Resolved Rate Control");

disp('All Lab 3 tests passed.');