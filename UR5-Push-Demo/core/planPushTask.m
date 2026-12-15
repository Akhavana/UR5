function P = planPushTask(c,qTeach,qMeasured,p2Measured,returnDistance)

% PLANPUSHTASK
% Forward and return pushing without rotating the pen.
%
% Maintains the same tool orientation throughout.
% Tool offset is compensated using c.gtc.
%
% Nominal planning: 10 segments
% Feedback planning: 7 remaining segments

qTeach = qTeach(:);
u = c.pushDirection(:);

rotationClearance = 0.050;

%% 1. Validate inputs

assert(numel(qTeach)==6 && ...
    all(isfinite(qTeach)) && isreal(qTeach));

assert(numel(u)==3 && ...
    abs(u(3))<1e-9 && ...
    abs(norm(u)-1)<1e-9);

assert(all(qTeach>=c.limits(:,1) & ...
    qTeach<=c.limits(:,2)));

%% 2. Calculate first contact

T = urFwdKin(qTeach,c.robotType)*c.gtc;

R = T(1:3,1:3);
p1 = T(1:3,4);

% assert(norm(R(:,3)-[0;0;-1]) < ...
%     2*sin(deg2rad(2)/2), ...
%     'Teach pen within 2 degrees of downward.');

% Make the pen exactly vertical
x = R(:,1);
x(3) = 0;
x = x/norm(x);

z = [0;0;-1];

R = [x,cross(z,x),z];

% Preserve taught position and find nearest IK solution
qAligned = nearestIK( ...
    [R,p1;0 0 0 1]*FINV(c.gtc), ...
    qTeach,c);

assert(norm(qAligned-qTeach,inf)<0.1, ...
    'Alignment too far from taught pose.');

%% 3. Check contact clearance

assert(p1(3)>c.boardZ+c.minTipHeight, ...
    'Tip too low.');

assert(p1(3)+c.gtc(3,4)-c.holderHeight > ...
    c.boardZ+c.cubeHeight+c.minHolderClearance, ...
    'Nominal holder vertical clearance insufficient.');

assert(p1(3)+c.tipLength<c.boardZ+c.cubeHeight, ...
    'Shaft does not overlap cube.');

% IMPORTANT:
% No rotation for the return push.
R2 = R;

%% 4. Calculate P2 using nominal or measured displacement

if nargin<3

    p2 = p1+c.distance*u;
    back = c.distance;

else

    p2 = p2Measured(:);
    back = returnDistance;

    assert(abs(back-c.distance)<=c.cubeTol, ...
        'Unexpected cube travel.');

    D = p2-p1;

    assert(norm(D-u*(u'*D))<=c.positionTol, ...
        'First endpoint moved off line.');

    assert(abs(u'*D-back)<=c.cubeTol, ...
        'Measured pen and cube travel disagree.');

end

%% 5. Calculate opposite contact and return endpoint

% Move from near face to far face.
% Include the pen radius on both sides.

p3 = p2+(c.cubeWidth+2*c.radius)*u;

% Return the cube toward its original position.
p4 = p3-back*u;

%% 6. Check cube footprint

v = cross([0;0;1],u);

for p = [p1,p2]

    center = p+(c.cubeWidth/2+c.radius)*u;

    corners = center+c.cubeWidth/2* ...
        [u+v,u-v,-u+v,-u-v];
    % 
    % assert( ...
    %     all(corners(1:2,:)>=c.boardMin,'all') && ...
    %     all(corners(1:2,:)<=c.boardMax,'all'), ...
    %     'Cube footprint outside calibrated board.');

end

%% 7. Calculate elevated waypoints

zHigh = max([ ...
    p1(3), ...
    p2(3), ...
    c.boardZ+c.cubeHeight+c.liftClearance]);

hi = @(p) [p(1:2);zHigh];

% Keep the extra 50 mm clearance beyond the cube.
% This is now an elevated transfer point.
% No rotation occurs here.

pFar = hi(p3)+rotationClearance*u;

fprintf('\nNO-ROTATION PUSHING MODE\n');

fprintf('Extra transfer clearance: %.1f mm\n', ...
    rotationClearance*1000);

disp('Elevated transfer point (mm):');
disp(pFar*1000);

disp('Tool offset in flange frame (mm):');
disp(c.gtc(1:3,4)*1000);

disp('Tool offset in base frame (mm):');
disp(R*c.gtc(1:3,4)*1000);

%% 8. Initialize plan

P.points = [p1,p2,p3,p4];

P.u = u;
P.qTeach = qTeach;
P.qHome = c.qHome(:);

P.segments = struct( ...
    'name',{}, ...
    'kind',{}, ...
    'Q',{}, ...
    'G',{});

%% 9. First push: segments 1-3

if nargin<3

    % Calculate elevated starting configuration
    % backwards from the taught contact.

    A = cart(p1,hi(p1),R,c);

    V = verifyPath(A,qAligned,c.limits);

    assert(V.ok, ...
        'Cannot lift from taught configuration: %s', ...
        V.reason);

    % Segment 1: Home to elevated start

    P.segments(end+1) = joint( ...
        'Home to elevated start', ...
        c.qHome,V.q(:,end),c);

    % Segment 2: Lower to first contact

    P.segments(end+1) = pack( ...
        'Lower to first contact', ...
        'Cartesian', ...
        fliplr(V.q), ...
        A(:,:,end:-1:1));

    % Segment 3: Push forward

    P.segments(end+1) = solve( ...
        'First push', ...
        cart(p1,p2,R,c), ...
        qAligned,c);

    q = P.segments(end).Q(:,end);

else

    % Start return planning from actual measured joints.

    q = qMeasured(:);

    actual = urFwdKin(q,c.robotType)*c.gtc;

    assert(norm(actual(1:3,4)-p2)<1e-8, ...
        'Measured position mismatch.');

    assert(norm(actual(1:3,1:3)-R,'fro')<0.003, ...
        'Measured orientation differs from taught pose.');

    R = actual(1:3,1:3);

    % IMPORTANT: preserve measured orientation.
    R2 = R;

end

%% 10. Segment 4: Lift after first push

P.segments(end+1) = solve( ...
    'Lift after first push', ...
    cart(p2,hi(p2),R,c), ...
    q,c);

%% 11. Segment 5: Translate above cube

% Move across the cube at the elevated height.
% Maintain the original pen orientation.

P.segments(end+1) = solve( ...
    'Translate above cube', ...
    cart(hi(p2),pFar,R,c), ...
    P.segments(end).Q(:,end),c);

%% 12. Segment 6: Approach opposite contact

% OLD VERSION:
% Rotate holder by 180 degrees.
%
% NEW VERSION:
% Translate horizontally toward P3.
% No rotation.
%
% Move back the extra 50 mm while elevated.

P.segments(end+1) = solve( ...
    'Approach opposite contact without rotation', ...
    cart(pFar,hi(p3),R,c), ...
    P.segments(end).Q(:,end),c);

%% 13. Segment 7: Lower to opposite contact

% Lower vertically while maintaining the same
% orientation used for the first push.

P.segments(end+1) = solve( ...
    'Lower to opposite contact', ...
    cart(hi(p3),p3,R2,c), ...
    P.segments(end).Q(:,end),c);

%% 14. Segment 8: Return push

% Move in the opposite direction without rotating.

P.segments(end+1) = solve( ...
    'Return push', ...
    cart(p3,p4,R2,c), ...
    P.segments(end).Q(:,end),c);

%% 15. Segment 9: Final lift

P.segments(end+1) = solve( ...
    'Final lift', ...
    cart(p4,hi(p4),R2,c), ...
    P.segments(end).Q(:,end),c);

%% 16. Segment 10: Return home

P.segments(end+1) = joint( ...
    'Return home', ...
    P.segments(end).Q(:,end), ...
    c.qHome,c);

%% 17. Verify complete trajectory

P.Q = [];
P.tip = [];

for i = 1:numel(P.segments)

    S = P.segments(i);
    Q = S.Q;

    % Check finite values and joint limits
    assert( ...
        all(isfinite(Q),'all') && ...
        all(Q>=c.limits(:,1) & ...
            Q<=c.limits(:,2),'all'), ...
        'Joint limit violation.');

    % Check maximum joint increment
    assert(max(abs(diff(Q,1,2)),[],'all')<=0.100001, ...
        'Excess joint step.');

    % Check continuity between segments
    if ~isempty(P.Q)

        assert(norm(P.Q(:,end)-Q(:,1),inf)<1e-6, ...
            'Segment discontinuity.');

    end

    % Check every waypoint
    for k = 1:size(Q,2)

        J = urBodyJacobian(Q(:,k),c.robotType);

        assert(min(svd(J))>=c.sigmaMin, ...
            'Near singularity.');

        g = urFwdKin(Q(:,k),c.robotType)*c.gtc;

        assert(g(3,4)>c.boardZ+c.minTipHeight, ...
            'Tip too low along path.');

        P.tip(:,end+1) = g(1:3,4);

    end

    P.Q = [P.Q,Q];

end

%% 18. Verify number of segments

if nargin<3

    assert(numel(P.segments)==10, ...
        'Expected 10 nominal segments.');

else

    assert(numel(P.segments)==7, ...
        'Expected 7 remaining segments.');

end

P.ok = true;

end


%% =========================================
% HELPER FUNCTIONS
% ==========================================

function G = cart(a,b,R,c)

% Generate Cartesian pen trajectory.
% createCartesianPath compensates for c.gtc.

N = max(2,ceil(norm(b-a)/0.002)+1);

G = createCartesianPath(a,b,R,c.gtc,N);

end


function S = solve(name,G,q,c)

% Verify initial Cartesian pose
assert(norm(urFwdKin(q,c.robotType)-G(:,:,1),'fro') ...
    <1e-4,'Start pose mismatch.');

% Verify complete Cartesian trajectory
V = verifyPath(G,q,c.limits);

assert(V.ok,'%s: %s',name,V.reason);

S = pack(name,'Cartesian',V.q,G);

end


function S = joint(name,a,b,c)

% Plan joint-space trajectory

V = planJointPath(a(:),b(:),c.limits);

assert(V.ok,'%s: %s',name,V.reason);

S = pack(name,'Joint',V.q,V.G);

end


function S = pack(name,kind,Q,G)

S = struct( ...
    'name',name, ...
    'kind',kind, ...
    'Q',Q, ...
    'G',G);

end


function q = nearestIK(g,q0,c)

% Find the valid IK solution nearest to q0.

A = ur5InvKin(g,c.robotType);

best = inf;
q = [];

for k = 1:size(A,2)

    a = A(:,k);

    if ~isreal(a) || any(~isfinite(a))
        continue;
    end

    % Select nearest equivalent joint angles
    a = a+2*pi*round((q0-a)/(2*pi));

    % Joint limits
    if any(a<c.limits(:,1) | a>c.limits(:,2))
        continue;
    end

    % Forward kinematics verification
    if norm(urFwdKin(a,c.robotType)-g,'fro')>1e-6
        continue;
    end

    % Singularity verification
    if min(svd(urBodyJacobian(a,c.robotType)))<c.sigmaMin
        continue;
    end

    % Distance from taught configuration
    d = norm(a-q0);

    if d<best
        best = d;
        q = a;
    end

end

assert(~isempty(q),'No feasible aligned IK solution.');

end