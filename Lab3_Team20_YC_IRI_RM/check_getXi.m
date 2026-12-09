function check_getXi
    % Check recovered twist coordinates and reconstructed transforms.
    cases = [zeros(6,1), [0.1; -0.2; 0.3; 0; 0; 0], ...
        [0; 0; 0; 0; 0; pi/2], [0.2; -0.1; 0.4; 0.3; -0.2; 0.5]];
    labels = ["Identity", "Translation", "Rotation", "Mixed twist"];
    
    for k = 1:size(cases,2)
        expected = cases(:,k);
        g = expm(SKEW6(expected));
        xi = getXi(g);
        twist_error = norm(xi - expected);
        pose_error = norm(expm(SKEW6(xi)) - g,'fro');
        fprintf('%s: twist error %.3g, transform error %.3g\n', ...
            labels(k),twist_error,pose_error);
        assert(twist_error < 1e-10 && pose_error < 1e-10,'getXi check failed.');
    end
end
