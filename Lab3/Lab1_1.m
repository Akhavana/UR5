% lab1_1.m
clear; clc;
setenv("ROS_DOMAIN_ID","6")
setenv("ROS_LOCALHOST_ONLY","1")
addpath("~/rdkdc_ws/src/rdkdc/ur5e_interface");

try
    ur5e = ur5_interface();
    pause(2);
    theta_current = ur5e.get_current_joints();
    disp('Initial joint angles:');
    disp(theta_current);
    q1 = ur5e.home;
    q2 = [0.2; -pi/2; 0; -pi/2; 0; 0];
    q3 = [0.2; -1.4; 0; -pi/2; 0; 0];
    q4 = [0; -1.4; 0.2; -pi/2; 0; 0];
    configurations = [q1, q2, q3, q4];
    move_time = 10;

    for k = 1:size(configurations, 2)
        fprintf('Configuration %d\n', k);
        ur5e.move_joints(configurations(:,k), move_time);
        pause(move_time);
        theta_current = ur5e.get_current_joints();
        disp(theta_current);
    end

    disp('Complete');
catch ME
    clear ur5e;
    rethrow(ME);
end
