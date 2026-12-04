function check_ur5e_ros
% Compare the predicted tool pose with tool0 in the isolated UR5e simulator.
assert(~isempty(getenv('ROS_DOMAIN_ID')) && ...
    strcmp(getenv('ROS_AUTOMATIC_DISCOVERY_RANGE'),'LOCALHOST'), ...
    'Start MATLAB in the same isolated local ROS domain as the simulator.');
poses = [0, -1.57, 0, -1.57, 0, 0;
         0.25, -1.25, 0.45, -1.35, 0.25, -0.2]';

ur = ur5_interface();
tf_frame.get_tf_tree();
tf_frame.get_tf_pub();
pause(2);
for k = 1:2
    target = poses(:,k);
    ur.move_joints(target,5);
    pause(8);
    q = ur.get_current_joints();
    assert(norm(q(:)-target,inf)<0.01,'Simulated arm did not settle at the target.');
    ros_pose = ur.get_current_transformation('base_link','tool0');
    predicted = urFwdKin(q,'ur5e');
    if k==1
        frame = tf_frame('base_link','Lab3_VerifiedTool',predicted);
    else
        frame.move_frame('base_link',predicted);
    end
    pause(2);
    position_error = norm(predicted(1:3,4)-ros_pose(1:3,4));
    rotation_error = norm(predicted(1:3,1:3)-ros_pose(1:3,1:3),'fro');
    fprintf('ROS pose %d: position %.12g m, rotation %.12g\n',k,position_error,rotation_error);
    assert(position_error<1e-5 && rotation_error<1e-5,'ROS pose comparison failed.');
end
disp('ROS pose checks passed.')
end
