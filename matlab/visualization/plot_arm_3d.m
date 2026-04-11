function plot_arm_3d(theta, L, title_str)
% plot_arm_3d.m  Draw the 3-DOF arm configuration in 3D.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Renders the three-link arm as a stick figure in 3D using the current
%   joint angles.  The base is fixed at the origin.  Forward kinematics
%   are applied to compute the positions of each joint and the end-effector.
%
%   Coordinate conventions:
%     theta1 — rotation about the z-axis (base yaw)
%     theta2 — elevation of the upper arm from horizontal
%     theta3 — elbow flexion relative to upper-arm direction
%
% Inputs:
%   theta     - [3x1] joint angles [theta1; theta2; theta3] in radians
%   L         - [1x3] link lengths [L1, L2, L3] in mm
%                      default: [10, 103, 230]
%   title_str - (optional) figure title string
%
% Usage:
%   figure;
%   plot_arm_3d([0.3; 0.8; -0.5], [10, 103, 230], 'Right arm at t=0');

    if nargin < 2 || isempty(L), L = [10, 103, 230]; end
    if nargin < 3, title_str = '3-DOF Arm Configuration'; end

    L1 = L(1);  L2 = L(2);  L3 = L(3);
    t1 = theta(1); t2 = theta(2); t3 = theta(3);

    % --- Forward kinematics: compute joint positions ---------------------
    % Joint 0: base origin
    P0 = [0; 0; 0];

    % Joint 1: end of link L1 (vertical base offset)
    P1 = [0; 0; L1];

    % Joint 2: end of link L2 (shoulder to elbow)
    r2 = L2 * cos(t2);
    P2 = [r2*cos(t1); r2*sin(t1); L1 + L2*sin(t2)];

    % End-effector: end of link L3
    r3 = L2*cos(t2) + L3*cos(t2+t3);
    P3 = [r3*cos(t1); r3*sin(t1); L1 + L2*sin(t2) + L3*sin(t2+t3)];

    pts = [P0, P1, P2, P3];

    % --- Draw arm --------------------------------------------------------
    cla; hold on;

    % Links
    link_colors = {'#555555', '#0072BD', '#D95319'};
    link_names  = {sprintf('L1 = %d mm', L1), ...
                   sprintf('L2 = %d mm', L2), ...
                   sprintf('L3 = %d mm', L3)};
    for i = 1:3
        plot3([pts(1,i), pts(1,i+1)], ...
              [pts(2,i), pts(2,i+1)], ...
              [pts(3,i), pts(3,i+1)], ...
              '-', 'Color', link_colors{i}, 'LineWidth', 4, ...
              'DisplayName', link_names{i});
    end

    % Joints
    scatter3(pts(1,:), pts(2,:), pts(3,:), 80, 'k', 'filled', ...
             'DisplayName', 'Joints');

    % End-effector marker
    scatter3(P3(1), P3(2), P3(3), 150, 'r', 'p', 'filled', ...
             'DisplayName', 'End-effector');

    % Base frame axes
    quiver3(0,0,0, 20,0,0, 'r', 'LineWidth',1.5, 'DisplayName','X');
    quiver3(0,0,0, 0,20,0, 'g', 'LineWidth',1.5, 'DisplayName','Y');
    quiver3(0,0,0, 0,0,20, 'b', 'LineWidth',1.5, 'DisplayName','Z');

    % Labels
    th_str = sprintf('\theta_1=%.1f°  \theta_2=%.1f°  \theta_3=%.1f°', ...
                     rad2deg(t1), rad2deg(t2), rad2deg(t3));
    text(P3(1)+5, P3(2)+5, P3(3)+5, ...
         sprintf('EE\n(%.0f, %.0f, %.0f)', P3(1), P3(2), P3(3)), ...
         'FontSize', 8, 'Color', 'r');

    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
    title({title_str, th_str}, 'FontSize', 10);
    legend('Location', 'northwest', 'FontSize', 8);
    grid on; axis equal;
    view(45, 30);

    % Workspace sphere (dashed)
    max_reach = L2 + L3;
    [sx, sy, sz] = sphere(30);
    surf(max_reach*sx, max_reach*sy, max_reach*sz, ...
         'FaceAlpha', 0.03, 'EdgeAlpha', 0.1, 'FaceColor', [0.5 0.5 0.5], ...
         'HandleVisibility', 'off');

    hold off;
end
