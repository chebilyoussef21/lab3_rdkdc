%check_urRRcontrol.m

function check_urRRcontrol
    type = 'ur5e';
    K = 0.5; %controller gain

    ur = ur5_interface();
    ur.activate_pos_control();
    
    tf_frame.get_tf_tree();
    tf_frame.get_tf_pub();
    pause(2);
    
    % initial & desired joint configs
    q_start = [0.25; -1.25; 0.45; -1.35; 0.8; -0.2];
    q_goal = [0.45; -1.05; 0.65; -1.15; 0.9; -0.1];
    
    % desired end effector pose
    gdesired = urFwdKin(q_goal,type);
    goal_frame = tf_frame('base_link','RR_Goal',gdesired); % to visualize desired pose in RVIZ

    %% Test 1: Successful convergence
    disp('Test 1: Controller convergence');
    
    % move robot to starting configuration
    q = ur.get_current_joints();
    duration = max(5,max(abs(q_start-q(:)))/0.20);
    ur.move_joints(q_start,duration);
    pause(duration+3);
    %input('Capture initial pose, then press Enter.'); 
    %-->technique inspired by other class with MATLAB to make sure we are able to take screenshots in time
    
    % Resolved rate controller
    finalerr = urRRcontrol(gdesired,K,ur,type);
    fprintf('Returned positional error: %.6f cm\n',finalerr);
    
    % Comparison of actual ROS2 pose with desired pose
    gactual = ur.get_current_transformation('base_link','tool0');
    position_error = 100*norm(gactual(1:3,4)-gdesired(1:3,4));
    fprintf('ROS2 positional error: %.6f cm\n',position_error);
    assert(finalerr >= 0,'Controller failed to converge.');
    %input('Capture final pose, then press Enter.');
    
    %% Test 2: Singularity detection
    disp('Test 2: Singularity detection');
    
    % Elbow singularity at theta3 = 0
    q_singular = q_start;
    q_singular(3) = 0;
    q = ur.get_current_joints();
    duration = max(5,max(abs(q_singular-q(:)))/0.20);
    ur.move_joints(q_singular,duration);
    pause(duration+3);
    
    % manipulability at current configuration
    q = ur.get_current_joints();
    mu = manipulability(urBodyJacobian(q,type),'sigmamin');
    fprintf('Minimum singular value: %.12g\n',mu);
    assert(mu < 0.01,'Robot is not sufficiently close to singularity.');
    
    % Controller should abort if everything works as expected
    finalerr = urRRcontrol(gdesired,K,ur,type);
    fprintf('Returned value: %.6f\n',finalerr);
    assert(finalerr == -1,'Singularity detection failed.');
    disp('Resolved rate controller tests passed.');
end