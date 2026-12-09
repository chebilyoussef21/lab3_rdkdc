clear;
clc;

addpath('/home/youssef-chebil/rdkdc_ws/src/rdkdc/ur5e_interface/');

% Initialize the UR interface
ur5e = ur5_interface();

pause(3);

ur5e.move_joints(zeros(6,1),20);
disp('DONE moving to 0 configuration');

pause(25);

q = ur5e.get_current_joints();
disp(rad2deg(q));

gst0 = ur5e.get_currenst_transformation('base_link','tool0');
disp("THIS IS GST0:")
disp(gst0);