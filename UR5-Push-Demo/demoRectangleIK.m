function P = demoRectangleIK(mode,L,W)
% Rectangle at the taught pen-tip height and orientation.
% demoRectangleIK('PLAN',0.030,0.020)  % no motion
% demoRectangleIK('ROBOT',0.030,0.020) % TA-supervised, from taught corner
% L and W are signed displacements along base X and Y, in meters.

if nargin<1, mode='PLAN'; end
if nargin<2, L=0.030; end
if nargin<3, W=0.020; end
mode=upper(char(mode));
P=struct('ok',false,'executed',false,'reason','','completedWaypoints',0);
try
    assert(ismember(mode,{'PLAN','ROBOT'}),'Use PLAN or ROBOT.');
    validateattributes(L,{'numeric'},{'scalar','real','finite','nonzero'});
    validateattributes(W,{'numeric'},{'scalar','real','finite','nonzero'});

    %% 1. Load the taught pen-tip pose

    c=pushConfig();
    assert(strcmp(c.robotType,'ur5'),'Expected UR5 kinematics.');
    file=fullfile(c.root,'RectangleContact.mat');
    assert(isfile(file),'Run teachRectangle first.');
    s=load(file,'qStart','robotType','gtc');
    assert(isfield(s,'qStart') && isfield(s,'robotType') && isfield(s,'gtc'), ...
        'Invalid teaching file. Reteach the rectangle.');
    assert(strcmp(s.robotType,c.robotType) && isequal(s.gtc,c.gtc), ...
        'Robot model or pen offset changed. Reteach.');
    qStart=s.qStart(:);
    validateJointConfig(qStart,c);
    g=urFwdKin(qStart,c.robotType)*c.gtc;
    p1=g(1:3,4);
    R=g(1:3,1:3);
    assert(norm(R(:,3)-[0;0;-1]) <= 2*sin(deg2rad(2)/2), ...
        'Pen must point down within 2 degrees.');
    % The rectangle always uses the taught Z, never the configured board Z.

    %% 2. Define the rectangle and final lift

    p2=p1+[L;0;0];
    p3=p1+[L;W;0];
    p4=p1+[0;W;0];
    corners=[p1,p2,p3,p4,p1];
    assert(all(corners(1:2,:)>=c.boardMin,'all') && ...
           all(corners(1:2,:)<=c.boardMax,'all'), ...
           'Rectangle is outside configured board bounds.');

    pLift=p1+[0;0;0.010]; % 10 mm lift after drawing
    points=[corners,pLift];

    %% 3. Generate Cartesian waypoints and solve IK

    step=0.002; % 2 mm maximum Cartesian waypoint spacing
    Q=qStart;
    tip=p1;
    edgeEnd=zeros(1,5);
    minTipZ=p1(3);
    assert(min(svd(urBodyJacobian(qStart,c.robotType)))>=c.sigmaMin, ...
        'Starting configuration is near a singularity.');
    assert(all(abs(sin(qStart([3,5])))>1e-10), ...
        'Starting configuration is at an elbow or wrist singularity.');

    for e=1:5
        N=max(2,ceil(norm(points(:,e+1)-points(:,e))/step)+1);
        G=createCartesianPath(points(:,e),points(:,e+1),R,c.gtc,N);
        for k=2:N  % first point already included
            gd=G(:,:,k);
            q=rectangleIK(gd,Q(:,end),c);

            % Sample the nominal joint-space interpolation too.
            ga=urFwdKin(Q(:,end),c.robotType)*c.gtc;
            gb=gd*c.gtc;
            for a=[0.25,0.50,0.75,1]
                qi=(1-a)*Q(:,end)+a*q;
                gi=urFwdKin(qi,c.robotType)*c.gtc;
                piRef=(1-a)*ga(1:3,4)+a*gb(1:3,4);
                assert(norm(gi(1:3,4)-piRef)<=c.positionTol, ...
                    'Interpolated pen deviates from Cartesian segment.');
                assert(norm(gi(1:3,1:3)-R,'fro')<=c.rotationTol, ...
                    'Interpolated pen orientation deviates.');
                assert(all(gi(1:2,4)>=c.boardMin) && ...
                    all(gi(1:2,4)<=c.boardMax), ...
                    'Interpolated path is outside board bounds.');
                minTipZ=min(minTipZ,gi(3,4));
                assert(min(svd(urBodyJacobian(qi,c.robotType)))>=c.sigmaMin, ...
                    'Interpolated joints near singularity.');
            end
            Q(:,end+1)=q;
            gActual=urFwdKin(q,c.robotType)*c.gtc;
            tip(:,end+1)=gActual(1:3,4);
        end
        edgeEnd(e)=size(Q,2);
    end

catch ME
    P.reason=ME.message;
    fprintf('Plan rejected: %s\n',P.reason);
    return;
end

P.ok=true;                 % sampled kinematics passed, not collision safety
P.heightOK=minTipZ>=c.boardZ-c.positionTol;
P.reason='Plan generated.';
P.minTipZ=minTipZ;
P.executed=false;
P.Q=Q;
P.tip=tip;
P.corners=corners;
P.edgeEnd=edgeEnd;
fprintf('Rectangle: %.1f x %.1f mm | %d motion steps\n', ...
    abs(L)*1000,abs(W)*1000,size(Q,2)-1);
fprintf('Taught Z: %.3f mm | Configured board Z: %.3f mm\n', ...
    1000*p1(3),1000*c.boardZ);
if ~P.heightOK
    fprintf('Plan preview only: calculated minimum tip Z %.3f mm is below the configured board. Verify calibration before motion.\n', ...
        1000*minTipZ);
end

%% 4. Preview the plan

figure('Name','UR5 rectangle IK');
d=edgeEnd(4);
plot3(1000*tip(1,1:d),1000*tip(2,1:d),1000*tip(3,1:d),'b-','LineWidth',2);
hold on;
plot3(1000*tip(1,d:end),1000*tip(2,d:end),1000*tip(3,d:end),'k--');
plot3(1000*corners(1,1:4),1000*corners(2,1:4),1000*corners(3,1:4),'ro');
for k=1:4
    text(1000*corners(1,k),1000*corners(2,k),1000*corners(3,k),sprintf(' P%d',k));
end
axis equal; grid on; view(3);
xlabel('Base X (mm)'); ylabel('Base Y (mm)'); zlabel('Base Z (mm)');
legend('Rectangle','Final lift','Corners','Location','best');
title('Nominal UR5 pen-tip trajectory');

if strcmp(mode,'PLAN'), return; end

%% 5. Execute from the taught corner

if ~P.heightOK
    P.reason='Verify board and pen calibration before physical motion.';
    disp(P.reason);
    return;
end
try
    verifyPhysicalRobot();
    ur=evalin('base','ur5e');
    assert(strcmpi(ur.get_current_control_mode(),'Position'), ...
        'Position mode required.');

    drawnow;
    approval=input(['TA: confirm stationary robot, correct model and geometry, ' ...
        'full swept clearance, suitable compliant pen/contact and stop access. ' ...
        'Type APPROVE: '],'s');
    if ~strcmp(approval,'APPROVE')
        P.reason='Cancelled.';
        disp(P.reason);
        return;
    end

    qNow=readJoints(ur,c);
    assert(norm(qNow-qStart,inf)<=c.endpointTol, ...
        'Starting configuration changed. Reposition and reteach.');

    P.measuredTip=nan(3,size(Q,2));
    P.measuredQ=nan(6,size(Q,2));
    P.jointError=nan(1,size(Q,2));
    P.positionError=nan(1,size(Q,2));
    g=urFwdKin(qNow,c.robotType)*c.gtc;
    assert(norm(g(1:3,4)-tip(:,1))<=c.positionTol && ...
        g(3,4)>=c.boardZ-c.positionTol, ...
        'Current tip differs from the verified starting pose.');
    P.measuredTip(:,1)=g(1:3,4);
    P.measuredQ(:,1)=qNow;

    for k=2:size(Q,2)
        assert(strcmpi(ur.get_current_control_mode(),'Position'), ...
            'Position mode lost.');
        qNow=readJoints(ur,c);
        assert(norm(qNow-Q(:,k-1),inf)<=c.endpointTol, ...
            'Unexpected starting joints.');

        moveTime=max(1,2*norm(Q(:,k)-qNow,inf)/min(c.maxSpeed,0.10));
        fprintf('Waypoint %d / %d\n',k,size(Q,2));
        ur.move_joints(Q(:,k),moveTime);
        pause(moveTime+2);

        qActual=readJoints(ur,c);
        g=urFwdKin(qActual,c.robotType)*c.gtc;
        P.measuredQ(:,k)=qActual;
        P.measuredTip(:,k)=g(1:3,4);
        P.jointError(k)=norm(qActual-Q(:,k),inf);
        P.positionError(k)=norm(g(1:3,4)-tip(:,k));
        if P.jointError(k)>c.endpointTol || ...
                P.positionError(k)>c.positionTol
            P.failedWaypoint=k;
            P.reason=sprintf('Tracking failure at waypoint %d: %.6f rad, %.3f mm.', ...
                k,P.jointError(k),1000*P.positionError(k));
            disp(P.reason);
            disp('No further waypoints will be sent. Inspect robot and controller.');
            % Returning from MATLAB is not a physical robot stop.
            return;
        end
        P.completedWaypoints=k-1;
    end
catch ME
    P.reason=ME.message;
    fprintf('Execution ended: %s\n',P.reason);
    disp('Inspect robot/controller before restarting.');
    return;
end

P.executed=true;
P.reason='All rectangle waypoints and final lift reached.';
disp(P.reason);
end

%% UR5-specific local IK selector (does not change cube-pushing helpers)
function qBest=rectangleIK(gd,qPrevious,c)
A=ur5InvKin(gd,c.robotType);
best=inf;
qBest=[];
for i=1:size(A,2)
    q=A(:,i);
    if ~isreal(q) || any(~isfinite(q)), continue; end
    kMin=ceil((c.limits(:,1)-q)/(2*pi));
    kMax=floor((c.limits(:,2)-q)/(2*pi));
    if any(kMin>kMax), continue; end
    k=round((qPrevious-q)/(2*pi));
    q=q+2*pi*max(kMin,min(kMax,k));
    if any(q<c.limits(:,1) | q>c.limits(:,2)), continue; end
    if norm(q-qPrevious,inf)>c.maxStep, continue; end
    if norm(urFwdKin(q,c.robotType)-gd,'fro')>1e-6, continue; end
    if min(svd(urBodyJacobian(q,c.robotType)))<c.sigmaMin, continue; end
    lo=min(q([3,5]),qPrevious([3,5]));
    hi=max(q([3,5]),qPrevious([3,5]));
    if any(ceil(lo/pi)<=floor(hi/pi)), continue; end
    distance=norm(q-qPrevious);
    if distance<best, best=distance; qBest=q; end
end
assert(~isempty(qBest),'No valid continuous UR5 IK solution. Reposition or reduce rectangle size/step.');
end

function q=readJoints(ur,c)
q=ur.get_current_joints();
q=q(:);
validateJointConfig(q,c);
end
