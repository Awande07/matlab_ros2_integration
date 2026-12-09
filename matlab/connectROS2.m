function ros = connectROS2(varargin)
%CONNECTROS2 Establish a MATLAB <-> ROS 2 connection for the six-axis arm.
%
%   ros = CONNECTROS2() creates a ros2node, a /joint_states publisher,
%   and returns a struct with fields:
%       ros.node        - ros2node
%       ros.pub         - ros2publisher for /joint_states
%       ros.jointNames  - cell array of 6 joint names
%       ros.profileFile - the Fast DDS UDP profile path used
%
%   ros = CONNECTROS2('Name','Value',...) accepts optional parameters:
%       'NodeName'      - ROS 2 node name (default '/matlab_arm_bridge')
%       'ProfilePath'   - Fast DDS UDP profile path
%                         (default '/home/awande/ros2_ws/fastdds_udp.xml')
%       'Topic'         - topic name (default '/joint_states')
%       'Verbose'       - logical, print progress (default true)
%
%   The profile MUST be set before the ros2node is created, otherwise
%   MATLAB uses the default Fast DDS SHM transport and messages are
%   silently dropped by the container (see README, "Critical Fix").
%
%   Example:
%       ros = connectROS2();
%       msg = ros2message(ros.pub);
%       msg.name = ros.jointNames;
%       msg.position = [0 0 0 0 0 0];
%       send(ros.pub, msg);

    % ---- Parse optional inputs ----
    p = inputParser;
    addParameter(p, 'NodeName',    '/matlab_arm_bridge', @ischar);
    addParameter(p, 'ProfilePath', '/home/awande/ros2_ws/fastdds_udp.xml', @ischar);
    addParameter(p, 'Topic',       '/joint_states', @ischar);
    addParameter(p, 'Verbose',     true, @islogical);
    parse(p, varargin{:});
    opts = p.Results;

    % ---- 1. Set Fast DDS UDP profile BEFORE creating the node ----
    if ~isfile(opts.ProfilePath)
        error('connectROS2:profileMissing', ...
            'Fast DDS profile not found at %s.\nCopy it from the integration project''s ros2/ folder to ~/ros2_ws/.', ...
            opts.ProfilePath);
    end
    setenv('FASTRTPS_DEFAULT_PROFILES_FILE', opts.ProfilePath);
    if opts.Verbose
        fprintf('[connectROS2] FASTRTPS_DEFAULT_PROFILES_FILE = %s\n', ...
            getenv('FASTRTPS_DEFAULT_PROFILES_FILE'));
    end

    % ---- 2. Create node ----
    % If a node with this name already exists, MATLAB reuses it.
    ros.node = ros2node(opts.NodeName);
    if opts.Verbose
        fprintf('[connectROS2] Node created: %s\n', ros.node.Name);
    end

    % ---- 3. Create publisher ----
    ros.pub = ros2publisher(ros.node, opts.Topic, 'sensor_msgs/JointState');
    if opts.Verbose
        fprintf('[connectROS2] Publisher: %s (sensor_msgs/JointState)\n', ...
            ros.pub.TopicName);
    end

    % ---- 4. Joint names (matches ros2_advanced URDF) ----
    ros.jointNames = {'joint1','joint2','joint3','joint4','joint5','joint6'};

    % ---- 5. Verify the publisher is live on the ROS graph ----
    % Quick sanity check: list topics from MATLAB's view.
    if opts.Verbose
        fprintf('[connectROS2] Verifying /joint_states is visible...\n');
    end
    pause(0.5);  % brief settle for DDS discovery
    try
        topicList = ros2("topic","list");
        if any(strcmp(topicList, opts.Topic))
            if opts.Verbose
                fprintf('[connectROS2] /joint_states is visible. Ready.\n');
            end
        else
            warning('connectROS2:topicNotVisible', ...
                '/joint_states not visible in MATLAB''s topic list after 0.5s. Is the ROS 2 container running?');
        end
    catch ME
        warning('connectROS2:topicCheckFailed', ...
            'Could not list topics: %s. Proceeding anyway.', ME.message);
    end

    if opts.Verbose
        fprintf('[connectROS2] Connection ready. Use ros.pub to publish.\n');
    end
end
