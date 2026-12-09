%check_manipulability.m

function check_manipulability
    type = 'ur5e';
     
    q = [0.25; -1.25; 0.45; -1.35; 0.8; -0.2]; % initial joint configuration
    
    % we vary joint 3 around the elbow singularity
    theta3 = linspace(-pi/4, pi/4, 101);

    %initializing arrays for each manipulability measure type
    sigma_min = zeros(size(theta3));
    det_jac = zeros(size(theta3));
    inv_cond = zeros(size(theta3));
    
    for i = 1:length(theta3)
        q(3) = theta3(i);
        Jb = urBodyJacobian(q, type);
        sigma_min(i) = manipulability(Jb, 'sigmamin');
        det_jac(i) = manipulability(Jb, 'detjac');
        inv_cond(i) = manipulability(Jb, 'invcond');
    end
    
    % Minimum singular value
    figure;
    plot(theta3, sigma_min, 'LineWidth', 2);
    xlabel('\theta_3 (rad)');
    ylabel('\sigma_{min}');
    title('Minimum Singular Value');
    grid on;
    
    % Determinant
    figure;
    plot(theta3, det_jac, 'LineWidth', 2);
    xlabel('\theta_3 (rad)');
    ylabel('|det(J_b)|');
    title('Jacobian Determinant');
    grid on;
    
    % Inverse condition number
    figure;
    plot(theta3, inv_cond, 'LineWidth', 2);
    xlabel('\theta_3 (rad)');
    ylabel('Inverse Condition Number');
    title('Inverse Condition Number');
    grid on;
end