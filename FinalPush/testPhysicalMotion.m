% testPhysicalMotion.m
clear; clc;

setenv("ROS_DOMAIN_ID","6");
setenv("ROS_LOCALHOST_ONLY","1");

addpath("~/rdkdc_ws/src/rdkdc/ur5e_interface");

ur5e = ur5_interface();
pause(2);

% Your taught home configuration
qHome = [
    1.30889809131622;
    -1.94902290920400;
    2.55794221559633;
    -2.29418387035512;
    -1.56250268617739;
    -0.196968857442037
    ];

% Read current configuration
qCurrent = ur5e.get_current_joints();
qCurrent = qCurrent(:);

disp('Initial joints (degrees):');
disp(rad2deg(qCurrent));

assert(norm(qCurrent-qHome,inf)<=0.001, ...
    'Robot is not at home.');

assert(strcmp(ur5e.get_current_control_mode(),'Position'), ...
    'Position mode required.');

% Move only Joint 1 by one degree
qTest = qCurrent;
qTest(1) = qTest(1) + deg2rad(1);

move_time = 10;

disp('Target joints (degrees):');
disp(rad2deg(qTest));

% Require supervised clearance and controller readiness
assert(strcmp(input('TA approves test motion? Type GO: ','s'),'GO'), ...
    'Test cancelled.');

% Move exactly like Lab 1
ur5e.move_joints(qTest,move_time);
pause(move_time+2);

% Measure actual movement
qFinal = ur5e.get_current_joints();
qFinal = qFinal(:);

disp('Actual joint movement (degrees):');
disp(rad2deg(qFinal-qCurrent));

fprintf('Tracking error: %.8f rad\n', ...
    norm(qFinal-qTest,inf));

assert(norm(qFinal-qTest,inf)<=0.001, ...
    'Physical motion test failed.');

disp('MOTION TEST PASSED');