%urRRcontrol.m

function finalerr = urRRcontrol(gdesired, K, ur, type)
    % First, we define our controller parameters
    Tstep = 0.5;                  % Time step (s)
    v_tol = 0.01;                 % Translational tolerance (m)
    w_tol = deg2rad(5);           % Rotational tolerance (rad)
    mu_tol = 0.01;                % Singularity threshold
    max_iter = 300;               % Maximum number of iterations
    speed_limit = 0.20;           % Joint velocity limit (rad/s)
    
    finalerr = -1;
    
    for k = 1:max_iter
        q = ur.get_current_joints(); %current joint angles
        q = q(:);

        gcurrent = urFwdKin(q, type); %current end effector pose

        gerror = FINV(gdesired)*gcurrent; %error transformation
    
        xi = getXi(gerror); %twist extraction & specifically velocity components
        v = xi(1:3);
        w = xi(4:6);
    
        Jb = urBodyJacobian(q, type); %body Jacobian

        % we check proximity to singularities to stop if so
        mu = manipulability(Jb, 'sigmamin'); 
        if mu < mu_tol
            disp('Controller aborted: Near singularity');
            return;
        end
    
        % we check if convergence has been achieved and wrap up if so
        if norm(v) < v_tol && norm(w) < w_tol
            % Compute final positional error in centimeters
            finalerr = 100*norm(gcurrent(1:3,4) - gdesired(1:3,4));
    
            fprintf('Convergence achieved after %d iterations\n', k);
            fprintf('Final positional error: %.4f cm\n', finalerr);
    
            return;
        end
    
        % we compute the desired joint velocities & scale them to see if
        % they exceed the speed limit
        q_dot = -K*(Jb\xi); 
        max_speed = max(abs(q_dot));
        if max_speed > speed_limit && max_speed ~= 0
            q_dot = q_dot*(speed_limit/max_speed);
        end
    
        % Discrete-time resolved rate control
        q_next = q + Tstep*q_dot;
    
        % we command robot to next joint config
        ur.move_joints(q_next, Tstep);
        pause(Tstep);
    
        % LOG for controller progress -> used this for debugging
        fprintf('Iteration %d: v = %.4f, w = %.4f, mu = %.4f\n', k, norm(v), norm(w), mu);
    end
    
    disp('Controller failed: Maximum iterations reached');
end