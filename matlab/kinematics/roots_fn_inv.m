function F = roots_fn_inv(theta, target)
% roots_fn_inv.m  Forward kinematics residual equations for the 3-DOF arm.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Evaluates the forward kinematics equations and returns the residual
%   vector F = FK(theta) - target.  Used as the system of equations passed
%   to Newton-Raphson inside compute_inv.m.
%
%   Link lengths (mm):
%     L1 = 10   (base offset / shoulder height)
%     L2 = 103  (upper arm)
%     L3 = 230  (forearm + gripper)
%
% Inputs:
%   theta  - [3x1] joint angles [theta1; theta2; theta3] in radians
%   target - [3x1] desired end-effector position [x; y; z] in mm
%
% Output:
%   F      - [3x1] residual vector (zero at the solution)

    % --- Link lengths (mm) ------------------------------------------------
    L1 = 10;
    L2 = 103;
    L3 = 230;

    t1 = theta(1);
    t2 = theta(2);
    t3 = theta(3);

    % --- Forward kinematics (planar 3-DOF, base rotation t1) --------------
    % x-y plane: base rotation about z-axis
    % Shoulder (t2) and elbow (t3) in the vertical plane
    r = L2 * cos(t2) + L3 * cos(t2 + t3);   % radial reach in base plane

    F = zeros(3, 1);
    F(1) = r * cos(t1)           - target(1);   % x residual
    F(2) = r * sin(t1)           - target(2);   % y residual
    F(3) = L1 + L2*sin(t2) + L3*sin(t2+t3) - target(3);  % z residual
end
