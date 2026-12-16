function teachRectangle()
c=pushConfig();
assert(strcmp(c.robotType,'ur5'),'Expected UR5 kinematics.');
qStart=captureJoints(c);
qStart=qStart(:);
validateJointConfig(qStart,c);
g=urFwdKin(qStart,c.robotType)*c.gtc;
p=g(1:3,4);
assert(norm(g(1:3,3)-[0;0;-1])<=2*sin(deg2rad(2)/2), ...
    'Pen must point down.');
assert(all(p(1:2)>=c.boardMin & p(1:2)<=c.boardMax) && ...
    p(3)>=c.boardZ-c.positionTol,'Verify board and pen calibration.');
saveCalibration(fullfile(c.root,'RectangleContact.mat'), ...
    struct('qStart',qStart,'robotType',c.robotType,'gtc',c.gtc));
disp('Taught pen tip (mm):');
disp(1000*p);
end
