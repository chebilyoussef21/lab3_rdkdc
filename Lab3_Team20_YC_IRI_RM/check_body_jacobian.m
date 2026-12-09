function check_body_jacobian
    % Compare the body Jacobian with central differences.
    poses = [0, -1.57, 0, -1.57, 0, 0;
             0.25, -1.25, 0.45, -1.35, 0.25, -0.2;
             0.2, -1.1, 0.7, -0.4, 0.5, 0.3]';
    h = 1e-6;
    for model = ["ur5e","ur5"]
        for k = 1:size(poses,2)
            q = poses(:,k);
            g = urFwdKin(q,model);
            numerical = zeros(6);
            for j = 1:6
                step = zeros(6,1);
                step(j) = h;
                derivative = g\((urFwdKin(q+step,model)-urFwdKin(q-step,model))/(2*h));
                W = (derivative(1:3,1:3)-derivative(1:3,1:3).')/2;
                numerical(:,j) = [derivative(1:3,4); W(3,2); W(1,3); W(2,1)];
            end
            error = norm(urBodyJacobian(q,model)-numerical,'fro');
            fprintf('Jacobian %s pose %d: %.12g\n',model,k,error);
            assert(error<1e-7,'Body Jacobian check failed.');
        end
    end
    disp('Body Jacobian checks passed.')
end
