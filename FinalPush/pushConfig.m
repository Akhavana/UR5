function c = pushConfig()
% SI units. Replace nominal values with TA-verified measurements.
c.robotType = 'ur5e';
c.gtc = eye(4); c.gtc(1:3,4) = [0.049;0;0.12228];
c.radius = 0.065/(2*pi);
c.tipLength = 0.010;
c.cubeWidth = 0.130;
c.cubeHeight = 0.130;

c.boardZ = 0.005;
% c.boardMin = [0.15;0.10]; c.boardMax = [0.55;0.40];

% c.boardMin = [-0.10; 0.10];
% c.boardMax = [ 0.15; 0.40];

c.boardMin = [-0.100; 0.100];
c.boardMax = [ 0.150; 0.550];

%c.pushDirection = [1;0;0]; % normal to first cube face, into cube
c.pushDirection = [0; 1; 0];
c.distance = 0.030;
c.liftClearance = 0.050;
c.minTipHeight = 0.010;
c.holderHeight = 0.046; % flange to lowest holder surface, excluding shaft
c.minHolderClearance = 0.010;
c.limits = repmat([-2*pi,2*pi],6,1); c.limits(3,:) = [-pi,pi];
c.sigmaMin = 0.01;
c.maxSpeed = 0.10; % rad/s, conservative command target
c.maxStep = 0.035;
c.endpointTol = 0.001; % rad
c.positionTol = 0.0003; % m
c.rotationTol = 0.001; % rad
c.cubeTol = 0.002;

c.physicalIKProfile = 'BOUNDED_TIMED';
c.physicalRRProfile = 'ADAPTIVE';


% c.physicalIKProfile = 'CONSERVATIVE'; % CONSERVATIVE or BOUNDED_TIMED
% c.physicalRRProfile = 'CONSERVATIVE'; % CONSERVATIVE or ADAPTIVE
c.sceneEnabled = true; % illustrative mock-hardware scene only
c.calibrated = true; % only set true after actual geometry, frames and limits verified
% Nominal offline examples only. Teach a safe, nonsingular home in lab.
%c.qHome = [-1.476070626762905;-1.715644449534558;-2.281317418090150;-2.286223439554878;0.880123863429440;0.785398163397449];

c.qHome = [
    1.30889809131622;
    -1.94902290920400;
    2.55794221559633;
    -2.29418387035512;
    -1.56250268617739;
    -0.196968857442037
    ];
end
