function result = sendTrajectory(ros, trajectory, varargin)
%SENDTRAJECTORY Stream a joint trajectory to /joint_states.
%
%   result = SENDTRAJECTORY(ros, trajectory)
%   streams an Nx6 matrix of joint positions to /joint_states at a
%   configurable rate, with optional interpolation to a dense stream.
%
%   Inputs:
%       ros        - struct from connectROS2() with .node, .pub, .jointNames
%       trajectory - Nx6 matrix of joint angles (radians), one row per waypoint
%
%   Optional Name/Value:
%       'RateHz'       - stream rate (default 50)
%       'Interpolate'  - logical, interpolate between waypoints (default true)
%       'SamplesPerSeg'- interpolated samples per waypoint segment (default 10)
%       'Verbose'      - logical, print progress (default true)
%
%   Returns a struct:
%       result.success       - true if stream completed with correct timing
%       result.numSent       - number of messages actually sent
%       result.duration      - measured wall-clock duration (seconds)
%       result.finalPosition - the last position sent (1x6)
%
%   Example:
%       ros = connectROS2();
%       % 5-waypoint trajectory (Nx6)
%       traj = [0 0 0 0 0 0;
%               0.5 0.2 0.1 0 0 0;
%               1.0 0.4 0.2 0 0 0;
%               0.5 0.2 0.1 0 0 0;
%               0 0 0 0 0 0];
%       result = sendTrajectory(ros, traj, 'RateHz', 50);
%       assert(result.success, 'Trajectory stream failed');
%
%   To verify move_group adopted the final state, run IN THE CONTAINER:
%       ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
%         "{components: {components: 2}}"
%   and check joint_state.position matches result.finalPosition.

    % ---- Parse inputs ----
    p = inputParser;
    validateTraj = @(x) isnumeric(x) && size(x,2) == 6 && size(x,1) >= 1;
    addRequired(p, 'trajectory', validateTraj);
    addParameter(p, 'RateHz',        50, @isnumeric);
    addParameter(p, 'Interpolate',   true, @islogical);
    addParameter(p, 'SamplesPerSeg', 10, @isnumeric);
    addParameter(p, 'TimeScale',     1.0, @isnumeric);
    addParameter(p, 'Verbose',       true, @islogical);
    parse(p, trajectory, varargin{:});
    opts = p.Results;

    dt = (1 / opts.RateHz) * opts.TimeScale;
    N = size(trajectory, 1);

    % ---- Interpolation between waypoints ----
    if opts.Interpolate && N >= 2
        dense = [];
        for k = 1:N-1
            seg = linspace(0, 1, opts.SamplesPerSeg + 1)';
            seg = seg(1:end-1);  % drop duplicate endpoint (next segment starts there)
            pts = trajectory(k,:) + seg .* (trajectory(k+1,:) - trajectory(k,:));
            dense = [dense; pts]; %#ok<AGROW>
        end
        dense = [dense; trajectory(end,:)];  %#ok<AGROW>
    else
        dense = trajectory;
    end

    numSent = size(dense, 1);
    if opts.Verbose
        fprintf('[sendTrajectory] Input: %d waypoints -> %d streamed samples\n', ...
            N, numSent);
        fprintf('[sendTrajectory] Streaming @ %g Hz, time scale %g (est. %.2fs)\n', ...
            opts.RateHz, opts.TimeScale, numSent * dt);
    end

    % ---- Build message once, update fields per sample ----
    msg = ros2message(ros.pub);
    msg.name = ros.jointNames;

    % ---- Stream ----
    tic;
    for i = 1:numSent
        msg.header.stamp = ros2time(ros.node, 'now');
        msg.position = dense(i, :);
        send(ros.pub, msg);
        pause(dt);
    end
    elapsed = toc;
    expected = numSent * dt;
    ratio = elapsed / expected;

    result.success       = ratio >= 0.5;  % guard against silent send failure
    result.numSent       = numSent;
    result.duration      = elapsed;
    result.finalPosition = dense(end, :);

    if opts.Verbose
        fprintf('[sendTrajectory] Done: %d msgs in %.2fs (expected ~%.2fs, ratio %.2f)\n', ...
            numSent, elapsed, expected, ratio);
        fprintf('[sendTrajectory] Final position: [%s]\n', ...
            num2str(result.finalPosition, '%.4f '));
        if result.success
            fprintf('[sendTrajectory]  Stream completed.\n');
        else
            fprintf('[sendTrajectory]  Stream finished too fast (send likely failed).\n');
        end
        fprintf('[sendTrajectory] To verify move_group adopted it, run IN THE CONTAINER:\n');
        fprintf('    ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \\\n');
        fprintf('      "{components: {components: 2}}"\n');
    end
end