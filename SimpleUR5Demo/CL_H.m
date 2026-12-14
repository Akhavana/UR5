clear ur5e ur;

setenv("ROS_DOMAIN_ID","6");
setenv("ROS_LOCALHOST_ONLY","1");

addpath("~/rdkdc_ws/src/rdkdc/ur5e_interface");
addpath("~/Desktop/rdk/UR5/FinalPush");

ur5e = ur5_interface();
pause(2);

disp(ur5e.get_current_control_mode());