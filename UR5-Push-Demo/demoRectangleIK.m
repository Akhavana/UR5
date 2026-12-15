function P = demoRectangleIK(mode,L,W)
% Rectangle in the base XY plane, starting from the live pen-tip pose.
% demoRectangleIK('PLAN',0.030,0.020)  % live feedback, no motion
% demoRectangleIK('ROBOT',0.030,0.020) % TA-supervised, from current pose
% L and W are signed displacements along base X and Y, in meters.

if nargin<1, mode='PLAN'; end
if nargin<2, L=0.030; end
if nargin<3, W=0.020; end
mode=upper(char(mode));
assert(ismember(mode,{'PLAN','ROBOT'}),'Use PLAN or ROBOT.');
validateattributes(L,{'numeric'},{'scalar','real','finite','nonzero'});
validateattributes(W,{'numeric'},{'scalar','real','finite','nonzero'});

%% 1. Read the current pen-tip pose

P=struct('ok',false,'executed',false,'reason','','failedWaypoint',[], ...
    'completedWaypoints',0);
c=pushConfig();
assert(strcmp(c.robotType,'ur5'),'Expected UR5 kinematics.');
if ~evalin('base','exist(''ur5e'',''var'')==1')
    P.reason='Run setup(''ROBOT'') first.';
    disp(P.reason);
    return;
end
if strcmp(mode,'ROBOT'), verifyPhysicalRobot(); end
ur=evalin('base','ur5e');
% Only read feedback; do not move during planning.
try
    qStart=readJoints(ur,c);
    P.qStart=qStart;
    g=urFwdKin(qStart,c.robotType)*c.gtc;
    p1=g(1:3,4);
    R=g(1:3,1:3);
    assert(norm(R(:,3)-[0;0;-1]) <= 2*sin(deg2rad(2)/2), ...
        'Pen must point down within 2 degrees.');
    assert(p1(3)>=c.boardZ-c.positionTol,'Tip below board. Check pen height and calibration.');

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
                assert(gi(3,4)>=c.boardZ-c.positionTol && ...
                    all(gi(1:2,4)>=c.boardMin) && all(gi(1:2,4)<=c.boardMax), ...
                    'Interpolated tip is outside board or below board.');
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
    fprintf('Plan not accepted: %s\n',P.reason);
    return; % no robot commands were issued
end

P.ok=true;                 % sampled kinematics passed, not collision safety
P.reason='Sampled kinematic plan accepted.';
P.executed=false;
P.Q=Q;
P.tip=tip;
P.corners=corners;
P.edgeEnd=edgeEnd;
fprintf('Rectangle: %.1f x %.1f mm | %d motion steps\n', ...
    abs(L)*1000,abs(W)*1000,size(Q,2)-1);
fprintf('Current tip height above board: %.3f mm\n',1000*(p1(3)-c.boardZ));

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

%% 5. Execute from the verified live starting pose

if ~strcmp(ur.get_current_control_mode(),'Position')
    P=reportStop(P,'Position mode required.',1);
    return;
end

drawnow;
% Review the newly calculated path, not a previous plan.
approval=input(['TA: confirm stationary physical UR5, calibrated pen tip, ' ...
    'board, full arm/holder swept clearance, contact suitability, safety ' ...
    'settings, and stop access. Type APPROVE: '],'s');
if ~strcmp(approval,'APPROVE')
    P=reportStop(P,'Cancelled.',[]);
    return;
end
qNow=readJoints(ur,c);
if norm(qNow-qStart,inf)>c.endpointTol
    P=reportStop(P,'Robot moved after planning. Inspect and replan.',1);
    return;
end

P.measuredTip=nan(3,size(Q,2));
P.measuredQ=nan(6,size(Q,2));
P.jointError=nan(1,size(Q,2));
P.positionError=nan(1,size(Q,2));
g=urFwdKin(qNow,c.robotType)*c.gtc;
P.measuredTip(:,1)=g(1:3,4);
P.measuredQ(:,1)=qNow;
P.jointError(1)=norm(qNow-Q(:,1),inf);
P.positionError(1)=norm(g(1:3,4)-tip(:,1));
if P.positionError(1)>c.positionTol
    P=reportStop(P,'Starting tip changed after planning. Inspect and replan.',1);
    return;
end

for k=2:size(Q,2)
    if ~strcmp(ur.get_current_control_mode(),'Position')
        P=reportStop(P,'Position mode lost.',k);
        return;
    end
    qNow=readJoints(ur,c);
    if norm(qNow-Q(:,k-1),inf)>c.endpointTol
        P=reportStop(P,'Unexpected starting joints.',k);
        return;
    end
    speed=min(c.maxSpeed,0.10); % conservative command target, not safety limit
    moveTime=max(1,2*norm(Q(:,k)-qNow,inf)/speed);
    ur.move_joints(Q(:,k),moveTime);
    pause(moveTime+0.25);
    qActual=readJoints(ur,c);
    g=urFwdKin(qActual,c.robotType)*c.gtc;
    P.measuredQ(:,k)=qActual;
    P.measuredTip(:,k)=g(1:3,4);
    P.jointError(k)=norm(qActual-Q(:,k),inf);
    P.positionError(k)=norm(g(1:3,4)-tip(:,k));

    if P.jointError(k)>c.endpointTol
        fprintf('Waypoint: %d / %d\n',k,size(Q,2));
        fprintf('Maximum joint error: %.6f rad\n',P.jointError(k));
        disp('Desired joints (rad):'); disp(Q(:,k));
        disp('Actual joints (rad):'); disp(qActual);
        P=reportStop(P,'Endpoint not reached.',k);
        return;
    end
    if P.positionError(k)>c.positionTol
        fprintf('FK tip error: %.3f mm\n',1000*P.positionError(k));
        P=reportStop(P,'Measured FK tip error exceeds tolerance.',k);
        return;
    end
    P.completedWaypoints=k-1;
end

P.executed=true;
P.reason='All waypoints and final lift completed.';
disp(P.reason);
disp('Inspect the actual drawing before claiming task success.');
end

function P=reportStop(P,message,k)
P.executed=false;
P.reason=message;
P.failedWaypoint=k;
fprintf('Execution ended: %s\n',message);
disp('No further waypoints will be sent. Inspect robot/controller before any restart.');
% Returning from MATLAB does not stop a motion already accepted by the controller.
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
