function q = inverse_kinematics(X_desired, q0, tol, max_iter)
% Joint angles in radians that reach X_desired in mm, by the Newton-Raphson method.
% q0 is the first guess. Stops with an error if no solution is found.
    if nargin < 3, tol = 1e-3; end
    if nargin < 4, max_iter = 300; end
    q = q0;
    for i = 1:max_iter
        F = forward_kinematics(q) - X_desired;
        if norm(F) < tol
            q = mod(q + pi/2, 2*pi) - pi/2;   % remove whole turns
            return
        end
        q = q - pinv(arm_jacobian(q)) * F;
    end
    error('No solution found. Try another first guess or check that the point is in reach.');
end
