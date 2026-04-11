function [theta, converged, iters] = compute_inv(target, theta0, tol, max_iter)
% compute_inv.m  Inverse kinematics via Newton-Raphson for a 3-DOF robot arm.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Solves the inverse kinematics problem for a 3-DOF serial manipulator
%   using the Newton-Raphson iterative method.  Given a desired end-effector
%   position in 3D space, the solver finds the joint angles [theta1, theta2,
%   theta3] that place the end-effector at that position.
%
%   Robot geometry (all lengths in mm):
%     L1 = 10   — base / shoulder-height offset
%     L2 = 103  — upper arm (shoulder to elbow)
%     L3 = 230  — forearm (elbow to end-effector)
%
%   Newton-Raphson update rule:
%     theta_{k+1} = theta_k - J(theta_k)^{-1} * F(theta_k)
%
%   where F(theta) = FK(theta) - target  (see roots_fn_inv.m)
%   and   J(theta) = dF/dtheta           (see drev_roots_fn_inv.m)
%
% Inputs:
%   target   - [3x1] desired end-effector position [x; y; z] in mm
%   theta0   - [3x1] initial joint angle guess in radians (default: zeros)
%   tol      - convergence tolerance on ||F|| (default: 1e-6)
%   max_iter - maximum Newton-Raphson iterations (default: 200)
%
% Outputs:
%   theta     - [3x1] solution joint angles [theta1; theta2; theta3] (rad)
%   converged - logical: true if ||F|| < tol at the solution
%   iters     - number of iterations taken
%
% Example:
%   target = [150; 0; 100];               % mm
%   [theta, ok, n] = compute_inv(target);
%   fprintf('Solution: %.4f  %.4f  %.4f rad  (converged=%d, iters=%d)\n', ...
%           theta(1), theta(2), theta(3), ok, n);

    % --- Defaults ---------------------------------------------------------
    if nargin < 2 || isempty(theta0),   theta0   = zeros(3,1); end
    if nargin < 3 || isempty(tol),      tol      = 1e-6;       end
    if nargin < 4 || isempty(max_iter), max_iter = 200;         end

    target = target(:);       % ensure column vector
    theta  = theta0(:);

    converged = false;
    iters     = 0;

    % --- Newton-Raphson loop ----------------------------------------------
    for k = 1:max_iter
        F = roots_fn_inv(theta, target);        % residual vector  [3x1]
        J = drev_roots_fn_inv(theta, target);   % Jacobian matrix  [3x3]

        % Check convergence
        err = norm(F);
        if err < tol
            converged = true;
            iters     = k;
            break;
        end

        % Solve linear system J * delta = -F
        if abs(det(J)) < 1e-10
            warning('compute_inv:singular', ...
                    'Jacobian nearly singular at iteration %d. Stopping.', k);
            iters = k;
            return;
        end

        delta = -J \ F;
        theta = theta + delta;

        % Wrap angles to [-pi, pi]
        theta = atan2(sin(theta), cos(theta));

        iters = k;
    end

    if ~converged
        warning('compute_inv:noConverge', ...
                'Newton-Raphson did not converge in %d iterations (err=%.2e).', ...
                max_iter, norm(roots_fn_inv(theta, target)));
    end
end
