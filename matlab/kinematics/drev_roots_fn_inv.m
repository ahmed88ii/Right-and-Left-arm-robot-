function J = drev_roots_fn_inv(theta, ~)
% drev_roots_fn_inv.m  Analytical Jacobian of the forward kinematics residuals.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Returns the 3×3 analytical Jacobian matrix J = dF/dtheta evaluated at
%   the current joint configuration theta.  Used by the Newton-Raphson
%   solver in compute_inv.m to compute the update step:
%
%       delta_theta = -J^{-1} * F(theta)
%
%   Link lengths (mm):
%     L1 = 10   (base offset)
%     L2 = 103  (upper arm)
%     L3 = 230  (forearm)
%
% Inputs:
%   theta - [3x1] joint angles [theta1; theta2; theta3] in radians
%   ~     - unused second argument (target position, kept for API consistency)
%
% Output:
%   J     - [3x3] Jacobian matrix

    % --- Link lengths (mm) ------------------------------------------------
    L2 = 103;
    L3 = 230;

    t1 = theta(1);
    t2 = theta(2);
    t3 = theta(3);

    % --- Intermediate quantities ------------------------------------------
    r      = L2*cos(t2) + L3*cos(t2+t3);
    dr_dt2 = -L2*sin(t2) - L3*sin(t2+t3);
    dr_dt3 = -L3*sin(t2+t3);

    % --- Jacobian rows ----------------------------------------------------
    % Row 1: dFx/dtheta
    J(1,1) = -r * sin(t1);
    J(1,2) =  dr_dt2 * cos(t1);
    J(1,3) =  dr_dt3 * cos(t1);

    % Row 2: dFy/dtheta
    J(2,1) =  r * cos(t1);
    J(2,2) =  dr_dt2 * sin(t1);
    J(2,3) =  dr_dt3 * sin(t1);

    % Row 3: dFz/dtheta
    J(3,1) =  0;
    J(3,2) =  L2*cos(t2) + L3*cos(t2+t3);
    J(3,3) =  L3*cos(t2+t3);
end
