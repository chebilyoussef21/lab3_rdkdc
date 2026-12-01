%urFwdKin.m

function gst_poe = urFwdKin(q, type)
    % robot length variables specified values from Fig 2 (IN METERS)
    if strcmpi(type, 'ur5')
        L0 = 0.0892;
        L1 = 0.425;
        L2 = 0.392;
        L3 = 0.1093;
        L4 = 0.09475;
        L5 = 0.0825;
    elseif strcmpi(type, 'ur5e')
        L0 = 0.1625;
        L1 = 0.425;
        L2 = 0.3922;
        L3 = 0.1333;
        L4 = 0.0997;
        L5 = 0.0996;
    else
        error('Invalid robot type');
    end
    
    % Twists use [v; w]. Keep the original UR5 geometry.
    if strcmpi(type, 'ur5e')
        % Zero-angle joint axes and moments in ROS base_link.
        xi1 = [0; 0; 0; 0; 0; 1];
        xi2 = [-L0; 0; 0; 0; 1; 0];
        xi3 = [-L0; 0; L1; 0; 1; 0];
        xi4 = [-L0; 0; L1+L2; 0; 1; 0];
        xi5 = [-L3; L1+L2; 0; 0; 0; -1];
        xi6 = [L4-L0; 0; L1+L2; 0; 1; 0];
        gst0 = [-1, 0, 0, L1+L2;
                 0, 0, 1, L3+L5;
                 0, 1, 0, L0-L4;
                 0, 0, 0, 1];
    else
        xi1 = [0; 0; 0; 0; 0; 1];
        xi2 = [-L0; 0; 0; 0; 1; 0];
        xi3 = [L0+L1; 0; 0; 0; -1; 0];
        xi4 = [-(L0+L1+L2); 0; 0; 0; 1; 0];
        xi5 = [L3; 0; 0; 0; 0; 1];
        xi6 = [-(L0+L1+L2+L4); 0; 0; 0; 1; 0];
        
        % zero configuration gst(0)
        gst0 = [
            1,  0, 0, 0;
            0,  0, 1, L3+L5;
            0, -1, 0, L0+L1+L2+L4;
            0,  0, 0, 1
            ];
        
    end

    % POE method  
    G = eye(4);
    Xi = [xi1, xi2, xi3, xi4, xi5, xi6]; % we store twists as columns so we can loop through them
    for i = 1:6
        xi_hat = SKEW6(Xi(:,i));
        gi = expm(xi_hat*q(i)); %takes us from se(3) to SE(3)
        G = G*gi;
    end
    gst_poe = G*gst0; % final forward kinematics POE result
end
