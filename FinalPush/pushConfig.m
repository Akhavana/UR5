function c = pushConfig()
% SI units. Replace nominal values with TA-verified measurements.
c.robotType = 'ur5e';
c.gtc = eye(4); c.gtc(1:3,4) = [0.049;0;0.12228];
c.radius = 0.010;
c.cubeWidth = 0.130;
c.cubeHeight = 0.130;
c.boardZ = 0.005;
c.boardMin = [0.15;0.10]; c.boardMax = [0.55;0.40];
c.pushDirection = [1;0;0]; % normal to first cube face, into cube
c.distance = 0.030;
c.liftClearance = 0.050;
c.minTipHeight = 0.010;
c.tipLength = 0.008;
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
c.physicalIKProfile = 'CONSERVATIVE'; % CONSERVATIVE or BOUNDED_TIMED
c.physicalRRProfile = 'CONSERVATIVE'; % CONSERVATIVE or ADAPTIVE
c.sceneEnabled = true; % illustrative mock-hardware scene only
c.calibrated = false; % only set true after actual geometry, frames and limits verified
% Nominal offline examples only. Teach a safe, nonsingular home in lab.
%c.qHome = [-1.476070626762905;-1.715644449534558;-2.281317418090150;-2.286223439554878;0.880123863429440;0.785398163397449];

c.qHome = [
    -1.601338046568310;
    -1.584291056434272;
    -2.035783021131901;
    2.049277750771276;
    -1.570796326794897;
    3.111050933816380
    ];
end
