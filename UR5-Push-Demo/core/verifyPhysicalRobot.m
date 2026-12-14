function verifyPhysicalRobot()
% Check the actual course ROS driver, not mock hardware.
assert(~isempty(getenv('ROS_DOMAIN_ID')),'Run setup(''ROBOT'',domain) first.');
cmd = ['env -u LD_LIBRARY_PATH -u LD_PRELOAD bash -c ' ...
       '''source /opt/ros/jazzy/setup.bash && source ~/rdkdc_ws/install/setup.bash && ' ...
       'ros2 param get /ur_mid_control_node use_fake_hardware'''];
[status,out]=system(cmd);
disp(out);
assert(status==0 && contains(lower(out),'boolean value is: false'), ...
    'Physical hardware not verified. Ask TA to check ROS launch/domain.');
end
