function success = sendJointGoal(ros, targetPositions, varargin)
%SENDJOINTGOAL Stream a joint target to /joint_states.
%
%   success = SENDJOINTGOAL(ros, targetPositions)
%   streams the 6-element joint target to /joint_states (N times at ~10 Hz)
%   and returns true if the stream completed cleanly (timing-verified).
%
%   NOTE: This function verifies that the message stream was sent
%   successfully. It does NOT verify that move_group adopted the target —
%   that requires moveit_msgs, which is not shipped with MATLAB ROS Toolbox.
%   To verify adoption, run from the ROS 2 container:
%       ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
%         "{components: {components: 2}}"
%   and check that joint_state.position matches targetPositions.
%
%   Optional Name/Value:
%       'NumSends' - how many messages to stream (default 20)
%       'RateHz'   - stream rate (default 10)
%       'Verbose'  - logical, print progress (default true)

% ---- Parse inputs ----
p = inputParser;
validateTarget = @(x) isnumeric(x) && numel(x) == 6 && isrow(x);
addRequired(p, 'targetPositions', validateTarget);
addParameter(p, 'NumSends', 20, @isnumeric);
addParameter(p, 'RateHz',   10, @isnumeric);
addParameter(p, 'Verbose',  true, @islogical);
parse(p, targetPositions, varargin{:});
opts = p.Results;

dt = 1 / opts.RateHz;

% ---- Build message ----
msg = ros2message(ros.pub);
msg.name     = ros.jointNames;
msg.position = targetPositions;

% ---- Stream N messages ----
if opts.Verbose
    fprintf('[sendJointGoal] Target: [%s]\n', ...
        num2str(targetPositions, '%.4f '));
    fprintf('[sendJointGoal] Streaming %d msgs @ %g Hz...\n', ...
        opts.NumSends, opts.RateHz);
end
tic;
for i = 1:opts.NumSends
    msg.header.stamp = ros2time(ros.node, 'now');
    send(ros.pub, msg);
    pause(dt);
end
elapsed = toc;
expected = opts.NumSends * dt;
ratio = elapsed / expected;

if opts.Verbose
    fprintf('[sendJointGoal] Done: %d msgs in %.2fs (expected ~%.2fs, ratio %.2f)\n', ...
        opts.NumSends, elapsed, expected, ratio);
end

% --- if the loop finished much faster than expected, send failed ----
if ratio < 0.5
    warning('sendJointGoal:tooFast', ...
        'Stream finished in %.2fs (expected ~%.2fs) — send() likely failed silently.', ...
        elapsed, expected);
    success = false;
    return;
end

success = true;
if opts.Verbose
    fprintf('[sendJointGoal]  Stream completed. To verify move_group adopted it:\n');
    fprintf('    ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \\\n');
    fprintf('      "{components: {components: 2}}"\n');
    fprintf('    (run in the ROS 2 container; check joint_state.position)\n');
end
end