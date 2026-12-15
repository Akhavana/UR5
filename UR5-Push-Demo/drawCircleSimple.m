function drawCircleSimple(c, ur5e)

% Draw a circle from the robot's current pen position.
% Robot must already be positioned at the desired circle center
% with the pen touching the board.

radius = 0.03;       % 3 cm
numPoints = 100;
moveTime = 0.15;     % Time per waypoint

% Get current robot configuration
q = ur5e.get_current_joints();
q = q(:);

% Get current pen pose
gTool = urFwdKin(q, c.robotType);
gTip = gTool * c.gtc;

% Circle center = current pen position
center = gTip(1:3,4);

% Keep current pen orientation
R = gTip(1:3,1:3);

% Generate circle in the board XY plane
theta = linspace(0, 2*pi, numPoints);

fprintf('Drawing circle with radius %.1f cm...\n', radius*100);

for i = 1:numPoints

    % Desired pen-tip position
    p = center + [radius*cos(theta(i));
                  radius*sin(theta(i));
                  0];

    % Desired pen-tip pose
    gDesiredTip = [R, p; 0 0 0 1];

    % Convert pen-tip pose to robot tool pose
    gDesiredTool = gDesiredTip / c.gtc;

    % Solve inverse kinematics
    Q = ur5InvKin(gDesiredTool, c.robotType);

    % Select solution closest to current configuration
    errors = vecnorm(Q - q, 2, 1);
    [~, idx] = min(errors);

    qNext = Q(:,idx);

    % Move robot
    ur5e.move_joints(qNext, moveTime);

    q = qNext;
end

fprintf('Circle complete!\n');

end
