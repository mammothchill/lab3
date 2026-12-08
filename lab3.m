%% Test 3(a): Forward Kinematics Verification
ur5 = ur5_interface();
pause(2);
robot_type = 'ur5e';

% init visualization frame in RVIZ
fwdKinToolFrame = tf_frame('base_link', 'fwdKinToolFrame', eye(4));
pause(1);

% test poses
q_poses = [
    zeros(6, 1), ...                                 % home
    [pi/4; -pi/3; pi/2; -pi/4; pi/6; 0], ...         % config 1
    [-pi/6; -pi/4; -pi/3; pi/2; -pi/4; pi/3]         % config 2
];

move_time = 15;

for i = 1:size(q_poses, 2)
    q = q_poses(:, i);
    
    % compute FK and move RVIZ frame
    g_calc = urFwdKin(q, robot_type);
    fwdKinToolFrame.move_frame('base_link', g_calc);
    
    % move ur5 to the same joint configuration
    ur5.move_joints(q, move_time);
    pause(move_time + 0.5);
    
    % get ground truth transform and compute error
    g_ros = ur5.get_current_transformation('base_link', 'tool0');
    err = norm(g_calc - g_ros);
    
    fprintf('Pose %d FK Matrix Error Norm: %.6e\n', i, err);
    disp('Computed g_st:'); disp(g_calc);
    disp('ROS2 g_st:'); disp(g_ros);
end
