function teachRectangle()
% Record rectangle corner with pen at drawing height or dry-run height.
% No motion is commanded.

c = pushConfig();
assert(strcmp(c.robotType,'ur5'),'Expected UR5 kinematics.');
assert(strcmp(input(['TA confirms robot is stationary, pen points down, ' ...
    'and tip is at the desired starting height? Type YES: '],'s'),'YES'), ...
    'Cancelled.');

qStart = captureJoints(c);
qStart = qStart(:);
validateJointConfig(qStart,c);

g = urFwdKin(qStart,c.robotType)*c.gtc;
p = g(1:3,4);
assert(norm(g(1:3,3)-[0;0;-1]) <= 2*sin(deg2rad(2)/2), ...
    'Teach with pen pointing down within 2 degrees.');
assert(all(p(1:2)>=c.boardMin & p(1:2)<=c.boardMax), ...
    'Starting tip is outside the board.');
assert(p(3)>=c.boardZ-c.positionTol, ...
    'Tip is below configured board height. Verify tool offset and board.');

disp('Starting joints (degrees):'); disp(rad2deg(qStart));
disp('Starting pen tip (mm):'); disp(1000*p);
fprintf('Tip height above board: %.3f mm\n',1000*(p(3)-c.boardZ));
assert(strcmp(input('Save this rectangle corner? Type SAVE: ','s'),'SAVE'), ...
    'Not saved.');

saveCalibration(fullfile(c.root,'RectangleContact.mat'), ...
    struct('qStart',qStart,'robotType',c.robotType,'gtc',c.gtc));
disp('Rectangle corner saved. Run demoRectangleIK(''PLAN'').');
end
