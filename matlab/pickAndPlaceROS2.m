function result = pickAndPlaceROS2(ros, varargin)
%PICKANDPLACEROS2 Pick-and-place demo: MATLAB trajectory -> ROS 2 /joint_states.
%
%   result = PICKANDPLACEROS2(ros)
%   runs the full pick-and-place sequence (9 waypoints, 241-point
%   trajectory) and streams it to the ROS 2 arm via /joint_states.
%
%   Requires the old MATLAB project on the path:
%       addpath(genpath('/home/awande/Documents/matlab_6axis_robot_arm/src'));
%
%   Name/Value:
%       'Mode'        - 'stream' (default) | 'visualize' | 'plot'
%                       'stream'    : stream only (no figure)
%                       'visualize' : MATLAB figure + stream simultaneously
%                       'plot'      : MATLAB figure only (no stream)
%       'RateHz'      - stream rate (default 50)
%       'TimeScale'   - multiply trajectory time (1 = original, 2 = half speed)
%       'Verbose'     - print progress (default true)
%
%   Returns struct with:
%       result.success       - stream completed with correct timing
%       result.numSent       - number of messages sent
%       result.duration      - measured duration (s)
%       result.finalPosition - last joint position sent (1x6)
%       result.trajectory    - the 241x6 trajectory matrix
%       result.collisionFound- true if any waypoint collides
%
%   Example:
%       ros = connectROS2();
%       result = pickAndPlaceROS2(ros, 'Mode', 'visualize');
%       assert(result.success, 'Pick-and-place stream failed');

    % ---- Parse inputs ----
    p = inputParser;
    addParameter(p, 'Mode',      'stream', @(x) ismember(x, {'stream','visualize','plot'}));
    addParameter(p, 'RateHz',    50, @isnumeric);
    addParameter(p, 'TimeScale', 1.0, @isnumeric);
    addParameter(p, 'Verbose',   true, @islogical);
    parse(p, varargin{:});
    opts = p.Results;

    result = struct('success', false, 'numSent', 0, 'duration', 0, ...
                    'finalPosition', [], 'trajectory', [], 'collisionFound', false);

    % ---- 1. Set up paths and robot ----
    if opts.Verbose
        fprintf('========================================\n');
        fprintf(' PICK AND PLACE (MATLAB -> ROS 2)\n');
        fprintf(' Mode: %s, Rate: %g Hz\n', opts.Mode, opts.RateHz);
        fprintf('========================================\n\n');
    end

    % Old project paths (idempotent — addpath is safe to call multiple times)
    oldProj = '/home/awande/Documents/matlab_6axis_robot_arm';
    addpath(genpath(fullfile(oldProj, 'src')));
    addpath(fullfile(oldProj, 'examples', 'pick_and_place'));

    robot = createRobot();
    params = robotParams();
    jointLimits = params.jointLimits;

    % ---- 2. Waypoints (same as old pickAndPlace.m) ----
    if opts.Verbose, fprintf(' Defining waypoints...\n'); end
    home         = [0,   0,   0,   0,   0, 0];
    approachPick = [0.2,-0.4, 0.4, 0,   0, 0];
    pickPos      = [0.2,-0.5, 0.5, 0,   0, 0];
    liftPick     = [0.2,-0.4, 0.4, 0,   0, 0];
    transfer     = [0.5,-0.3, 0.3, 0.2, 0.3, 0];
    approachPlace= [0.5,-0.2, 0.2, 0.2, 0.3, 0];
    placePos     = [0.5,-0.1, 0.1, 0.2, 0.3, 0];
    liftPlace    = [0.5,-0.2, 0.2, 0.2, 0.3, 0];
    returnHome   = [0,   0,   0,   0,   0, 0];

    waypoints = [home; approachPick; pickPos; liftPick; transfer; ...
                 approachPlace; placePos; liftPlace; returnHome];

    % ---- 3. Joint limit check ----
    for i = 1:size(waypoints,1)
        for j = 1:6
            if waypoints(i,j) < jointLimits(j,1) || waypoints(i,j) > jointLimits(j,2)
                error('pickAndPlaceROS2:limitViolation', ...
                    'Waypoint %d joint %d = %.3f outside [%.2f, %.2f]', ...
                    i, j, waypoints(i,j), jointLimits(j,1), jointLimits(j,2));
            end
        end
    end

    % ---- 4. Generate 241-point trajectory ----
    if opts.Verbose, fprintf(' Generating trajectory...\n'); end
    numPoints = 30;
    totalPoints = (size(waypoints,1)-1) * numPoints + 1;
    trajectory = zeros(totalPoints, 6);
    timeVec = zeros(totalPoints, 1);

    maxVel = [1.0;1.0;1.0;1.5;1.5;2.0];
    maxAcc = [2.0;2.0;2.0;3.0;3.0;4.0];
    dt = 0.02;

    currentTime = 0;
    for i = 1:size(waypoints,1)-1
        startIdx = (i-1)*numPoints + 1;
        endIdx = i*numPoints + 1;
        [segTraj, ~, ~, segTime] = trajectoryConstraints(...
            waypoints(i,:)', waypoints(i+1,:)', numPoints+1, maxVel, maxAcc, dt);
        trajectory(startIdx:endIdx,:) = segTraj;
        timeVec(startIdx:endIdx) = segTime + currentTime;
        currentTime = currentTime + segTime(end);
    end
    if opts.Verbose
        fprintf('   %d points, %.2f s\n', totalPoints, currentTime);
    end

    % ---- 5. Obstacles + collision check ----
    if opts.Verbose, fprintf(' Checking collisions...\n'); end
    obstacles = {
        struct('type','sphere',  'center',[0.35,0.1,0.3], 'radius',0.1),
        struct('type','cylinder','base',  [0.4,-0.1,0],  'height',0.5, 'radius',0.05),
    };
    for i = 1:size(trajectory,1)
        [collision, ~] = obstacleCheck(robot, trajectory(i,:), obstacles);
        if collision
            result.collisionFound = true;
            if opts.Verbose
                fprintf('   ⚠ Collision at frame %d/%d\n', i, totalPoints);
            end
            break;
        end
    end
    if opts.Verbose && ~result.collisionFound
        fprintf('   No collisions\n');
    end

    % ----6.  MATLAB visualization ----
    if strcmp(opts.Mode, 'plot') || strcmp(opts.Mode, 'visualize')
        warning('pickAndPlaceROS2:visualizationTodo', ...
            'Visualization modes are not yet implemented. Use ''Mode'',''stream''.');
        % TODO: implement fast local animation (borrow from old pickAndPlace.m)
    end

    % ---- 7. Stream to ROS 2  ----
    if ~strcmp(opts.Mode, 'plot')
        if opts.Verbose
            fprintf('\n Streaming trajectory to ROS 2...\n');
        end
        streamResult = sendTrajectory(ros, trajectory, ...
            'RateHz', opts.RateHz, ...
            'Interpolate', false, ...      % trajectory is already dense
            'TimeScale', opts.TimeScale, ...
            'Verbose', opts.Verbose);
        result.success       = streamResult.success;
        result.numSent       = streamResult.numSent;
        result.duration      = streamResult.duration;
        result.finalPosition = streamResult.finalPosition;
    end

    result.trajectory = trajectory;

    % ---- 8. Summary ----
    if opts.Verbose
        fprintf('\n========================================\n');
        fprintf(' PICK AND PLACE SUMMARY\n');
        fprintf('========================================\n');
        fprintf('  Mode:          %s\n', opts.Mode);
        fprintf('  Waypoints:     %d\n', size(waypoints,1));
        fprintf('  Points:        %d\n', totalPoints);
        fprintf('  Duration:      %.2f s\n', currentTime);
        fprintf('  Collisions:    %s\n', string(result.collisionFound));
        if ~strcmp(opts.Mode, 'plot')
            fprintf('  ROS 2 stream:  %s (%d msgs)\n', ...
                string(result.success), result.numSent);
            fprintf('  To verify move_group adopted final position:\n');
            fprintf('    ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \\\n');
            fprintf('      "{components: {components: 2}}"\n');
            fprintf('    Expected: position=[%s]\n', num2str(result.finalPosition, '%.3f '));
        end
        fprintf('========================================\n');
    end
end