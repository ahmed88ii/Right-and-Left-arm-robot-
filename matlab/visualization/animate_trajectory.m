function animate_trajectory(theta_traj, L, title_str, gif_filename)
% animate_trajectory.m  Animate the arm moving through a pre-computed trajectory.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Renders an animation of the 3-DOF arm executing a trajectory specified
%   as a sequence of joint-angle vectors.  If gif_filename is provided and
%   a results/ directory exists, the animation is also exported as an
%   animated GIF at 20 fps.
%
% Inputs:
%   theta_traj   - [3 x M] joint angles over time (radians)
%   L            - [1x3] link lengths [L1, L2, L3] in mm
%   title_str    - (optional) window title
%   gif_filename - (optional) output GIF filename (saved to results/)
%
% Usage:
%   [theta, ~, ~] = trajectory_generator([], 'flag', 0.02);
%   animate_trajectory(theta, [10,103,230], 'Flag Waving', 'flag.gif');

    if nargin < 2 || isempty(L), L = [10, 103, 230]; end
    if nargin < 3 || isempty(title_str), title_str = 'Arm Trajectory'; end
    if nargin < 4, gif_filename = ''; end

    M       = size(theta_traj, 2);
    SKIP    = max(1, floor(M / 150));   % render at most ~150 frames
    fig     = figure('Name', title_str, 'Position', [50 50 700 600]);
    save_gif = ~isempty(gif_filename) && isfolder('results');

    for i = 1:SKIP:M
        clf(fig);
        ax = axes('Parent', fig);  %#ok<LAXES>
        plot_arm_3d(theta_traj(:,i), L, ...
                    sprintf('%s  [frame %d/%d]', title_str, i, M));

        drawnow limitrate;

        if save_gif
            frame = getframe(fig);
            img   = frame2im(frame);
            [imind, cm] = rgb2ind(img, 256);
            gif_path = fullfile('results', gif_filename);
            if i == 1
                imwrite(imind, cm, gif_path, 'gif', ...
                        'Loopcount', inf, 'DelayTime', 0.05);
            else
                imwrite(imind, cm, gif_path, 'gif', ...
                        'WriteMode', 'append', 'DelayTime', 0.05);
            end
        end
    end

    if save_gif
        fprintf('  GIF saved: results/%s\n', gif_filename);
    end
end
