% main_simulation.m
% =========================================================================
% Main entry point: simulate and visualise the right & left arm robot.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   1. Generates the flag-waving trajectory (right arm) and the
%      traffic-guard trajectory (left arm) using trajectory_generator.m.
%   2. Plots joint angles over time for both arms.
%   3. Calls plot_arm_3d.m to visualise start/end configurations.
%   4. Calls animate_trajectory.m to render the full motion.
%
% Dependencies:
%   matlab/kinematics/compute_inv.m
%   matlab/kinematics/trajectory_generator.m
%   matlab/visualization/plot_arm_3d.m
%   matlab/visualization/animate_trajectory.m
%
% Usage (from repo root):
%   addpath(genpath('matlab'));
%   run('matlab/kinematics/main_simulation.m')
% =========================================================================

clear; clc; close all;
addpath(genpath(fullfile(fileparts(mfilename('fullpath')), '..')));

fprintf('=====================================================\n');
fprintf('  Right & Left Arm Robot — Main Simulation\n');
fprintf('  Author: Ahmed Abdelkader (2004439)\n');
fprintf('=====================================================\n\n');

DT = 0.02;   % 50 Hz simulation rate

% =========================================================================
% 1. Generate trajectories
% =========================================================================
fprintf('[1/4] Generating flag-waving trajectory (right arm)...\n');
[theta_flag, pos_flag, t_flag] = trajectory_generator([], 'flag', DT);
fprintf('      %d time steps, %.2f s total.\n', numel(t_flag), t_flag(end));

fprintf('[2/4] Generating traffic-guard trajectory (left arm)...\n');
[theta_traffic, pos_traffic, t_traffic] = trajectory_generator([], 'traffic', DT);
fprintf('      %d time steps, %.2f s total.\n\n', numel(t_traffic), t_traffic(end));

% =========================================================================
% 2. Plot joint angles
% =========================================================================
fprintf('[3/4] Plotting joint angles...\n');

joint_labels = {'\theta_1 (base)', '\theta_2 (shoulder)', '\theta_3 (elbow)'};
colors       = {'#0072BD', '#D95319', '#EDB120'};

fig_j = figure('Name', 'Joint Angles — Both Arms', ...
               'Position', [100 100 1100 500]);

% Right arm (flag waving)
subplot(1, 2, 1);
hold on;
for j = 1:3
    plot(t_flag, rad2deg(theta_flag(j,:)), 'Color', colors{j}, ...
         'LineWidth', 1.5, 'DisplayName', joint_labels{j});
end
xlabel('Time (s)'); ylabel('Angle (deg)');
title('Right Arm — Flag Waving');
legend('Location', 'best'); grid on;

% Left arm (traffic guard)
subplot(1, 2, 2);
hold on;
for j = 1:3
    plot(t_traffic, rad2deg(theta_traffic(j,:)), 'Color', colors{j}, ...
         'LineWidth', 1.5, 'DisplayName', joint_labels{j});
end
xlabel('Time (s)'); ylabel('Angle (deg)');
title('Left Arm — Traffic Guard');
legend('Location', 'best'); grid on;

sgtitle('Joint Angle Profiles');
saveas(fig_j, fullfile('results', 'joint_angles.png'));

% =========================================================================
% 3. Plot end-effector paths in 3D
% =========================================================================
fig_path = figure('Name', 'End-Effector Paths', 'Position', [200 100 900 600]);
hold on;

plot3(pos_flag(1,:),    pos_flag(2,:),    pos_flag(3,:), ...
      'b-', 'LineWidth', 1.8, 'DisplayName', 'Right arm (flag)');
plot3(pos_traffic(1,:), pos_traffic(2,:), pos_traffic(3,:), ...
      'r-', 'LineWidth', 1.8, 'DisplayName', 'Left arm (traffic)');

% Mark start and end
plot3(pos_flag(1,1),    pos_flag(2,1),    pos_flag(3,1),    'bo', 'MarkerSize', 10, 'MarkerFaceColor','b');
plot3(pos_flag(1,end),  pos_flag(2,end),  pos_flag(3,end),  'bs', 'MarkerSize', 10, 'MarkerFaceColor','b');
plot3(pos_traffic(1,1), pos_traffic(2,1), pos_traffic(3,1), 'ro', 'MarkerSize', 10, 'MarkerFaceColor','r');
plot3(pos_traffic(1,end),pos_traffic(2,end),pos_traffic(3,end),'rs','MarkerSize',10,'MarkerFaceColor','r');

xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('End-Effector Paths in 3D');
legend('Location', 'best'); grid on; view(45, 30);
saveas(fig_path, fullfile('results', 'ee_paths_3d.png'));

% =========================================================================
% 4. Visualise arm configurations and animate
% =========================================================================
fprintf('[4/4] Visualising arm configurations...\n');

% Link lengths
L = [10, 103, 230];

% Static start/end frames
fig_cfg = figure('Name', 'Arm Configurations', 'Position', [300 100 1100 500]);
subplot(1, 2, 1);
plot_arm_3d(theta_flag(:,1),   L, 'Right Arm — Start');
subplot(1, 2, 2);
plot_arm_3d(theta_flag(:,end), L, 'Right Arm — End');
saveas(fig_cfg, fullfile('results', 'arm_configurations.png'));

% Animations (saved as GIF if results/ folder exists)
fprintf('Animating right arm (flag waving)...\n');
animate_trajectory(theta_flag,   L, 'Right Arm — Flag Waving',   'right_arm_flag.gif');

fprintf('Animating left arm (traffic guard)...\n');
animate_trajectory(theta_traffic, L, 'Left Arm — Traffic Guard', 'left_arm_traffic.gif');

fprintf('\nSimulation complete. Results saved to results/\n');
