%lab3.m 
% Lab 3 - Testing and Validation

clear;
clc;
close all;

%% Forward Kinematics
check_fwd_kins;

%% Body Jacobian
check_body_jacobian;

%% Manipulability
check_manipulability;

%% Twist Extraction
check_getXi;

%% Resolved Rate Control
check_urRRcontrol;

disp('All Lab 3 tests passed.');