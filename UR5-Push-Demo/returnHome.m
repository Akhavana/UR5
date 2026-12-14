% returnHome.m
clc;

% Use the same home as the demos, including an optional local update.
c = pushConfig();
qHome = c.qHome;
validateJointConfig(qHome,c);
verifyPhysicalRobot();

assert(exist('ur5e','var') == 1, ...
    'Initialize ur5e first.');

assert(strcmp(ur5e.get_current_control_mode(), ...
    'Position'), 'Position control required.');

% Read ANY current configuration
qCurrent = ur5e.get_current_joints();
qCurrent = qCurrent(:);
validateJointConfig(qCurrent,c);

disp('Current joints (degrees):');
disp(rad2deg(qCurrent));

disp('Target home (degrees):');
disp(rad2deg(qHome));

% Check whether already home
homeError = norm(qCurrent-qHome,inf);

if homeError <= 0.001
    disp('Robot is already at home.');
    return;
end

% Calculate conservative movement duration
maxSpeed = 0.10; % rad/s
move_time = max(10, 2*homeError/maxSpeed);

fprintf('Movement duration: %.2f seconds\n',move_time);

% Verify path
H = planJointPath(qCurrent,qHome,c.limits);

if ~H.ok
    fprintf('Path rejected: %s\n',H.reason);
    disp('TA must reposition robot using pendant.');
    return;
end

for k=1:size(H.G,3)
    g=H.G(:,:,k)*c.gtc;
    assert(g(3,4)>c.boardZ+c.minTipHeight,'Home path too low. Ask TA for pendant recovery.');
end
fprintf('Minimum sigma: %.6f\n',min(H.sigma));

% Physical approval
approval = input(['TA confirms controller readiness, ' ...
    'pen clear of cube and full swept clearance? Type MOVE_HOME: '],'s');

if ~strcmp(approval,'MOVE_HOME')
    disp('Movement cancelled.');
    return;
end

% Ensure starting configuration has not changed
qCheck = ur5e.get_current_joints();

assert(norm(qCheck(:)-qCurrent,inf)<=0.001, ...
    'Starting configuration changed.');

% Execute using professor interface
ur5e.move_joints(qHome,move_time);

pause(move_time+2);

% Verify final position
qFinal = ur5e.get_current_joints();

homeError = norm(qFinal(:)-qHome,inf);

fprintf('Home error: %.6f rad\n',homeError);

assert(homeError<=0.001, ...
    'Robot did not reach home.');

disp('HOME REACHED SUCCESSFULLY');
