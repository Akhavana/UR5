function c = pushConfig()
% SI units. Replace nominal values with TA-verified measurements.
c.robotType = 'ur5';
c.gtc = eye(4); c.gtc(1:3,4) = [0.049;0;0.12228];
%c.radius = 0.065/(2*pi);

c.radius = 0.0085
c.tipLength = 0.010;
c.cubeWidth = 0.130;
c.cubeHeight = 0.130;

c.boardZ = 0.005;


c.boardMin = [-0.100; 0.100];
c.boardMax = [ 0.150; 0.550];

c.pushDirection = [0; 1; 0];
c.distance = 0.030;
c.liftClearance = 0.050;
c.minTipHeight = 0.010;
c.holderHeight = 0.046; % flange to lowest holder surface, excluding shaft
c.minHolderClearance = 0.010;
c.limits = repmat([-2*pi,2*pi],6,1); c.limits(3,:) = [-pi,pi];
c.sigmaMin = 0.01;
c.maxSpeed = 0.25; % rad/s, conservative command target
c.maxStep = 0.035;
c.endpointTol = 0.001; % rad
c.positionTol = 0.0003; % m
c.rotationTol = 0.001; % rad
c.cubeTol = 0.002;

c.physicalIKProfile = 'BOUNDED_TIMED';
c.physicalRRProfile = 'ADAPTIVE';
c.sceneEnabled = true;
% Local calibration is loaded by demoConfig; TA approval is still required.
c.calibrated = false;
c.root = fileparts(mfilename('fullpath'));
c.resultsDir = fullfile(c.root,'results');
c.qHome = defaultHome();
homeFile = fullfile(c.root,'HomeConfig.mat');
if isfile(homeFile)
    s = load(homeFile,'qHome');
    assert(isfield(s,'qHome'),'Invalid HomeConfig.mat. Run resetHome.');
    c.qHome = s.qHome(:);
end
end
