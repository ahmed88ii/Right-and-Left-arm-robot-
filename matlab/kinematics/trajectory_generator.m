function [theta_traj, pos_traj, t_vec] = trajectory_generator(waypoints, motion_type, dt)
% trajectory_generator.m  Generate smooth joint-space trajectories for the arm.
%
% Author      : Ahmed Abdelkader (ID: 2004439)
% Project     : Right & Left Arm Robot — MATLAB/Simscape + Arduino
% Date        : 2024
% License     : MIT
%
% Description :
%   Generates a smooth, time-parameterised trajectory through a set of 3D
%   Cartesian waypoints.  Two motion types are supported:
%
%   'flag'    — Flag-waving trajectory for the right arm.
%               Oscillates the forearm through an arc resembling a
%               flag-waving gesture (elbow up-and-over cycles).
%
%   'traffic' — Traffic-guard trajectory for the left arm.
%               Sweeps the arm from a neutral rest pose to a fully
%               extended horizontal stop position and back, mimicking a
%               crossing-guard hand signal.
%
%   Cubic spline interpolation is used in Cartesian space to ensure
%   velocity continuity at waypoints.  Inverse kinematics (compute_inv.m)
%   converts each interpolated Cartesian point to joint angles.
%
% Inputs:
%   waypoints   - [3 x N] matrix of N end-effector positions [x;y;z] in mm
%   motion_type - string: 'flag' | 'traffic' | 'custom'
%   dt          - time step in seconds (default: 0.05 s → 20 Hz)
%
% Outputs:
%   theta_traj - [3 x M] joint angles over time (radians)
%   pos_traj   - [3 x M] end-effector positions over time (mm)
%   t_vec      - [1 x M] time vector (seconds)
%
% Example:
%   wp = flag_waypoints();
%   [theta, pos, t] = trajectory_generator(wp, 'flag', 0.02);

    if nargin < 3 || isempty(dt), dt = 0.05; end

    % --- Select built-in waypoints if none provided -----------------------
    if nargin < 1 || isempty(waypoints)
        switch lower(motion_type)
            case 'flag',    waypoints = flag_waypoints();
            case 'traffic', waypoints = traffic_waypoints();
            otherwise,      error('Provide waypoints or use ''flag''/''traffic''.');
        end
    end

    N = size(waypoints, 2);
    if N < 2
        error('trajectory_generator:fewPoints', 'Need at least 2 waypoints.');
    end

    % --- Timing: equal-time segments, 2 s between waypoints --------------
    seg_time = 2.0;
    t_wp     = (0:N-1) * seg_time;
    t_vec    = t_wp(1) : dt : t_wp(end);
    M        = numel(t_vec);

    % --- Cubic spline interpolation in Cartesian space -------------------
    pos_traj = zeros(3, M);
    for dim = 1:3
        pos_traj(dim, :) = spline(t_wp, waypoints(dim, :), t_vec);
    end

    % --- Inverse kinematics for each interpolated point ------------------
    theta_traj = zeros(3, M);
    theta_prev = zeros(3, 1);   % warm start from previous solution

    for i = 1:M
        [th, ok] = compute_inv(pos_traj(:,i), theta_prev);
        if ok
            theta_traj(:, i) = th;
            theta_prev        = th;
        else
            % Fall back to previous angles on IK failure
            theta_traj(:, i) = theta_prev;
        end
    end
end


% =========================================================================
% Built-in waypoint sets
% =========================================================================

function wp = flag_waypoints()
% FLAG_WAYPOINTS  Cartesian waypoints (mm) for the flag-waving motion.
%
%   The right arm starts at rest, raises the flag, then performs two
%   oscillating sweeps before returning to rest.
%
%   Coordinate frame: x = forward, y = lateral, z = up.

    wp = [
    % x      y      z    (mm)
      100,   0,    50;    % 1: neutral / rest
      120,   30,  150;    % 2: raise arm
      130,   60,  200;    % 3: top of wave
      110,   30,  170;    % 4: mid-wave down
      130,   60,  200;    % 5: top of wave (repeat)
      110,   30,  170;    % 6: mid-wave down (repeat)
      100,   0,    50;    % 7: return to rest
    ]';
end


function wp = traffic_waypoints()
% TRAFFIC_WAYPOINTS  Cartesian waypoints (mm) for the traffic-guard signal.
%
%   The left arm starts at rest beside the body, sweeps horizontally to
%   the full-extension stop position, holds briefly, then returns.

    wp = [
    % x      y      z    (mm)
      50,    0,    80;    % 1: rest / beside body
      80,  -40,   100;    % 2: begin lateral sweep
     100,  -80,   110;    % 3: half extension
     110, -120,   110;    % 4: full extension (stop signal)
     110, -120,   110;    % 5: hold at stop (duplicate = pause)
      80,  -40,   100;    % 6: sweep back
      50,    0,    80;    % 7: return to rest
    ]';
end
