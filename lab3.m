%% Test 3(a): Forward Kinematics Verification
ur5 = ur5_interface(); % Matches your Lab 1 setup (use ur_interface() if Lab 3 updated it)
pause(2);
robot_type = 'ur5e';   % Switch to 'ur5' if running UR5 in RViz

% Initialize visualization frame in RViz
fwdKinToolFrame = tf_frame('base_link', 'fwdKinToolFrame', eye(4));
pause(1);

% Test Poses (6x1 joint vectors in radians)
q_poses = [
    zeros(6, 1), ...                                 % Pose 1: Home / Zero configuration
    [pi/4; -pi/3; pi/2; -pi/4; pi/6; 0], ...         % Pose 2: General configuration 1
    [-pi/6; -pi/4; -pi/3; pi/2; -pi/4; pi/3]         % Pose 3: General configuration 2
];

move_time = 5;

for i = 1:size(q_poses, 2)
    q = q_poses(:, i);
    
    % Compute forward kinematics and move RViz marker frame
    g_calc = urFwdKin(q, robot_type);
    fwdKinToolFrame.move_frame('base_link', g_calc);
    
    % Move simulated robot to the same joint configuration
    ur5.move_joints(q, move_time);
    pause(move_time + 0.5);
    
    % Query ground truth transform from ROS2 and compute error
    g_ros = ur5.get_current_transformation('base_link', 'tool0');
    err = norm(g_calc - g_ros);
    
    fprintf('Pose %d FK Matrix Error Norm: %.6e\n', i, err);
    disp('Computed g_st:'); disp(g_calc);
    disp('ROS2 g_st:'); disp(g_ros);
end