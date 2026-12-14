% returnHome.m
clc;

% Exact physical UR5e taught home
qHome = [
    1.30889809131622;
    -1.94902290920400;
    2.55794221559633;
    -2.29418387035512;
    -1.56250268617739;
    -0.196968857442037
    ];

move_time = 10;

% Check existing interface
assert(exist('ur5e','var') == 1, ...
    'Initialize ur5e first.');

% Verify controller mode
assert(strcmp(ur5e.get_current_control_mode(), ...
    'Position'), 'Position control required.');

% Read current position
qCurrent = ur5e.get_current_joints();
qCurrent = qCurrent(:);

disp('Current joint angles:');
disp(rad2deg(qCurrent));

disp('Target home angles:');
disp(rad2deg(qHome));

% Verify return path
c = pushConfig();
H = planJointPath(qCurrent,qHome,c.limits);

assert(H.ok,H.reason);

fprintf('Minimum sigma: %.6f\n',min(H.sigma));

% Physical approval
approval = input(['TA confirms direct joint-space ' ...
    'return path is clear and controller is ready? ' ...
    'Type MOVE_HOME: '],'s');

assert(strcmp(approval,'MOVE_HOME'), ...
    'Movement cancelled.');

% Same movement mechanism as Lab 1
ur5e.move_joints(qHome,move_time);

pause(move_time + 2);

% Verify final position
qCurrent = ur5e.get_current_joints();
qCurrent = qCurrent(:);

homeError = norm(qCurrent-qHome,inf);

fprintf('Home error: %.6f rad\n',homeError);

assert(homeError <= 0.001, ...
    'Robot did not reach home.');

disp('HOME REACHED SUCCESSFULLY');