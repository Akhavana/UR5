function result = demoCircle(method,mode,c,qTeach,ur)
% DEMOCIRCLE  Draw a 3 cm radius circle using the taught pen-contact pose.
%
% Usage:
%   P = demoCircle('IK','PLAN',c,qTeach);
%   P = demoCircle('RR','PLAN',c,qTeach);
%   R = demoCircle('IK','ROBOT',c,qTeach,ur);
%   R = demoCircle('RR','ROBOT',c,qTeach,ur);
%
% Inputs:
%   method : 'IK' or 'RR'
%   mode   : 'PLAN' or 'ROBOT'
%   c      : project configuration structure (pushConfig output)
%   qTeach : 6x1 joint configuration taught with the pen touching the board
%            at the CENTER of the intended circle
%   ur     : initialized UR interface; required only for ROBOT mode
%
% Assumptions:
%   - The whiteboard is parallel to the base XY plane.
%   - The taught pen-tip pose is the circle CENTER and is already at board
%     contact height. The pen orientation is held fixed.
%   - c.gtc maps tool0 to the pen-tip frame, as in the push-task code.
%   - Project functions urFwdKin, urBodyJacobian, ur5InvKin, FINV, and getXi
%     are on the MATLAB path.
%
% IMPORTANT:
%   Run PLAN first. ROBOT mode is intentionally gated by explicit operator
%   confirmation. This is not a certified collision-avoidance or safety system.
%   Have a TA verify the contact height, board bounds, clearance, and stop
%   procedure before physical motion. Do not use this as an emergency stop.

    if nargin < 4
        error('Usage: demoCircle(method,mode,c,qTeach[,ur]).');
    end

    method = upper(char(method));
    mode = upper(char(mode));
    assert(ismember(method,{'IK','RR'}),'Method must be IK or RR.');
    assert(ismember(mode,{'PLAN','ROBOT'}),'Mode must be PLAN or ROBOT.');

    qTeach = qTeach(:);
    assert(numel(qTeach)==6 && all(isfinite(qTeach)) && isreal(qTeach), ...
        'qTeach must be a finite real 6x1 vector.');
    assert(all(qTeach >= c.limits(:,1) & qTeach <= c.limits(:,2)), ...
        'Taught configuration violates joint limits.');

    if strcmp(mode,'ROBOT')
        assert(nargin >= 5 && ~isempty(ur), ...
            'Pass the initialized UR interface as the fifth argument.');
        assert(isfield(c,'calibrated') && c.calibrated, ...
            'Physical calibration/TA approval is required.');
        assert(strcmp(ur.get_current_control_mode(),'Position'), ...
            'Robot must be in Position control mode.');
        qNow = readJoints(ur,c);
        assert(norm(qNow-qTeach,inf) <= c.endpointTol, ...
            ['Robot must already be at the taught whiteboard-contact ' ...
             'configuration. Do not move to contact automatically.']);
        fprintf('\nPHYSICAL CIRCLE DRAWING: TA supervision required.\n');
    end

    P = planCircle(c,qTeach);
    result = P;

    fprintf('\nCircle plan: radius %.1f mm, diameter %.1f mm\n', ...
        1000*P.radius,2000*P.radius);
    fprintf('Cartesian drawing points: %d\n',size(P.tipPath,2));
    fprintf('Circle center (mm): [%.2f %.2f %.2f]\n', ...
        1000*P.center(1),1000*P.center(2),1000*P.center(3));

    plotCirclePlan(P);

    if strcmp(mode,'PLAN')
        disp('PLAN complete. No robot motion was commanded.');
        return;
    end

    assert(strcmp(input([ ...
        'TA: verify pen contact, board clearance, full circle footprint, ' ...
        'and emergency-stop readiness. Type DRAW to continue: '],'s'),'DRAW'), ...
        'Physical drawing cancelled.');

    result.ok = false;
    result.completedSegments = 0;
    result.segmentResults = cell(1,numel(P.segments));
    result.method = method;
    result.mode = mode;
    result.startJoints = readJoints(ur,c);

    try
        for s = 1:numel(P.segments)
            S = P.segments(s);
            fprintf('\nSegment %d/%d: %s\n',s,numel(P.segments),S.name);

            assert(strcmp(input([ ...
                'TA: inspect the next segment and confirm robot is ready. ' ...
                'Type GO: '],'s'),'GO'), ...
                'Segment cancelled.');

            q = readJoints(ur,c);
            assert(norm(q-S.Q(:,1),inf) <= c.endpointTol, ...
                'Measured start does not match planned segment start.');

            if strcmp(method,'RR') && strcmp(S.kind,'Cartesian')
                out = executeRRSegment(S,c,ur);
            else
                out = executeIKSegment(S,c,ur);
            end

            result.segmentResults{s} = out;
            result.completedSegments = s;
        end

        result.finalJoints = readJoints(ur,c);
        result.homeError = norm(result.finalJoints-c.qHome(:),inf);
        result.ok = result.completedSegments==numel(P.segments) && ...
                    result.homeError<=c.endpointTol;
        fprintf('\nCircle task complete. Returned-home error: %.6f rad\n', ...
            result.homeError);
        fprintf('Task status: %d\n',result.ok);

    catch err
        result.reason = err.message;
        fprintf(2,'\nCIRCLE TASK INTERRUPTED: %s\n',err.message);
        fprintf(2,'Completed segments: %d\n',result.completedSegments);
        fprintf(2,'No additional motion commands will be sent.\n');
        fprintf(2,'Inspect the robot and use the TA recovery procedure.\n');
        rethrow(err);
    end
end


function P = planCircle(c,qTeach)
% Construct lift, transfer, lower, draw, lift, and return-home segments.

    radius = 0.030;
    lift = 0.050;
    pointsPerCircle = 121;  % includes both 0 and 2*pi

    gTipTeach = urFwdKin(qTeach,c.robotType)*c.gtc;
    R = gTipTeach(1:3,1:3);
    center = gTipTeach(1:3,4);

    % The current implementation assumes the board is horizontal and the
    % pen points along the negative base-Z direction.
    assert(norm(R(:,3)-[0;0;-1]) < 0.05, ...
        'Taught pen axis is not sufficiently vertical/downward.');
    assert(abs(center(3)-c.boardZ) < 0.002, ...
        ['Taught pen-tip height is not close to c.boardZ. Verify the ' ...
         'board coordinate and taught contact height before proceeding.']);

    theta = linspace(0,2*pi,pointsPerCircle);
    circle = [center(1)+radius*cos(theta); ...
              center(2)+radius*sin(theta); ...
              center(3)*ones(size(theta))];

    % Board footprint check. Use the radius-expanded bounding box.
    assert(center(1)-radius >= c.boardMin(1) && ...
           center(1)+radius <= c.boardMax(1) && ...
           center(2)-radius >= c.boardMin(2) && ...
           center(2)+radius <= c.boardMax(2), ...
           'The 3 cm radius circle extends outside the calibrated board.');

    centerHigh = center + [0;0;lift];
    startHigh = circle(:,1) + [0;0;lift];
    endHigh = circle(:,end) + [0;0;lift];

    P.radius = radius;
    P.center = center;
    P.circle = circle;
    P.tipPath = [centerHigh, startHigh, circle, endHigh];
    P.qTeach = qTeach;
    P.segments = struct('name',{},'kind',{},'Q',{},'G',{});

    q = qTeach;

    % 1. Lift straight off the board from the taught contact point.
    [S,q] = makeCartesianSegment('Lift from board',center,centerHigh,R,q,c, ...
        'Cartesian',25);
    P.segments(end+1) = S;

    % 2. Move above the circle start point without touching the board.
    [S,q] = makeCartesianSegment('Move above circle start', ...
        centerHigh,startHigh,R,q,c,'Cartesian',25);
    P.segments(end+1) = S;

    % 3. Lower to the taught board-contact height.
    [S,q] = makeCartesianSegment('Lower to drawing height', ...
        startHigh,circle(:,1),R,q,c,'Cartesian',25);
    P.segments(end+1) = S;

    % 4. Draw one full circle at constant height and orientation.
    [S,q] = makeCartesianSegment('Draw circle', ...
        circle(:,1),circle(:,end),R,q,c,'Cartesian',pointsPerCircle, circle);
    P.segments(end+1) = S;

    % 5. Lift from the end of the circle.
    [S,q] = makeCartesianSegment('Lift from board', ...
        circle(:,end),endHigh,R,q,c,'Cartesian',25);
    P.segments(end+1) = S;

    % 6. Return home in joint space. The robot is elevated before this move.
    qHome = c.qHome(:);
    Qhome = interpolateJoints(q,qHome, ...
        max(2,ceil(norm(qHome-q,inf)/0.025)+1));
    validateJointPath(Qhome,c);
    Ghome = zeros(4,4,size(Qhome,2));
    for k=1:size(Qhome,2)
        Ghome(:,:,k) = urFwdKin(Qhome(:,k),c.robotType);
    end
    P.segments(end+1) = struct('name','Return home','kind','Joint', ...
        'Q',Qhome,'G',Ghome);

    % Store the desired pen-tip path for visualization.
    P.tipPath = [];
    for s=1:numel(P.segments)
        for k=1:size(P.segments(s).Q,2)
            g = urFwdKin(P.segments(s).Q(:,k),c.robotType)*c.gtc;
            P.tipPath(:,end+1) = g(1:3,4); %#ok<AGROW>
        end
    end
    P.ok = true;
end


function [S,qEnd] = makeCartesianSegment(name,p0,p1,R,qStart,c,kind,N,customPath)
    if nargin < 9
        customPath = [];
    end
    if isempty(customPath)
        a = linspace(0,1,N);
        path = p0 + (p1-p0).*a;
    else
        path = customPath;
    end

    n = size(path,2);
    G = zeros(4,4,n);
    Q = zeros(6,n);
    qPrev = qStart;

    for k=1:n
        gTip = [R,path(:,k);0 0 0 1];
        gTool = gTip / c.gtc;
        G(:,:,k) = gTool;
        qPrev = nearestIK(gTool,qPrev,c);
        Q(:,k) = qPrev;

        % Verify the actual FK solution against the desired tool pose.
        gCheck = urFwdKin(qPrev,c.robotType);
        assert(norm(gCheck-gTool,'fro') < 2e-4, ...
            '%s: IK/FK pose verification failed at point %d.',name,k);

        % For intentional drawing contact, the tip is at the taught
        % contact height. For all other points, ensure it is not below it.
        pCheck = (gCheck*c.gtc);
        assert(pCheck(3,4) >= c.boardZ-0.002, ...
            '%s: pen tip falls below the board plane.',name);
        validateOneJoint(qPrev,c);
    end

    validateJointPath(Q,c);
    S = struct('name',name,'kind',kind,'Q',Q,'G',G);
    qEnd = Q(:,end);
end


function q = nearestIK(g,q0,c)
    A = ur5InvKin(g,c.robotType);
    best = inf;
    q = [];

    for j=1:size(A,2)
        a = A(:,j);
        if ~isreal(a) || any(~isfinite(a)), continue; end

        % Choose equivalent angles nearest the previous solution.
        a = a + 2*pi*round((q0-a)/(2*pi));
        if any(a<c.limits(:,1) | a>c.limits(:,2)), continue; end

        if norm(urFwdKin(a,c.robotType)-g,'fro') > 2e-4, continue; end

        J = urBodyJacobian(a,c.robotType);
        if min(svd(J)) < c.sigmaMin, continue; end

        d = norm(a-q0);
        if d<best
            best=d;
            q=a;
        end
    end

    assert(~isempty(q),'No feasible IK solution for a circle waypoint.');
end


function out = executeIKSegment(S,c,ur)
    Q = S.Q;
    q0 = readJoints(ur,c);
    assert(norm(q0-Q(:,1),inf)<=c.endpointTol, ...
        'IK segment start mismatch.');

    speed = c.maxSpeed;
    increments = max(abs(diff(Q,1,2)),[],1);
    intervals = [max(0.5,2*norm(Q(:,1)-q0,inf)/speed), ...
                 max(0.05,2*increments/speed)];

    assert(max(abs(diff([q0,Q],1,2)./intervals),[],'all')<=speed+1e-9, ...
        'Joint speed limit exceeded.');

    ur.move_joints(Q,intervals);
    waitForJoints(ur,Q(:,end),c, max(5,sum(intervals)+5));

    out.name = S.name;
    out.qEnd = readJoints(ur,c);
    out.iterations = 0;
end


function out = executeRRSegment(S,c,ur)
    % Resolved-rate tracking of each Cartesian tool0 waypoint.
    Qref = S.Q;
    G = S.G;
    q = readJoints(ur,c);
    assert(norm(q-Qref(:,1),inf)<=c.endpointTol, ...
        'RR segment start mismatch.');

    iterations = 0;
    minSigma = inf;

    for k=2:size(G,3)
        gd = G(:,:,k);
        converged = false;

        for iter=1:100
            q = readJoints(ur,c);
            gst = urFwdKin(q,c.robotType);
            xi = getXi(FINV(gd)*gst);
            xi = xi(:);

            posErr = norm(gst(1:3,4)-gd(1:3,4));
            rotErr = norm(xi(1:3));

            if posErr <= c.positionTol/3 && ...
               rotErr <= c.rotationTol/3 && ...
               norm(q-Qref(:,k),inf) <= c.endpointTol
                converged = true;
                break;
            end

            Jb = urBodyJacobian(q,c.robotType);
            sigma = min(svd(Jb));
            minSigma = min(minSigma,sigma);
            assert(sigma>=c.sigmaMin,'RR near-singularity threshold reached.');

            dq = -0.8*(Jb\xi);
            assert(isreal(dq) && all(isfinite(dq)), ...
                'Invalid RR joint correction.');
            dq = dq*min(1,c.maxStep/max(norm(dq,inf),eps));
            qNext = q+dq;

            assert(all(qNext>=c.limits(:,1) & qNext<=c.limits(:,2)), ...
                'RR correction violates joint limits.');
            assert(norm(qNext-Qref(:,k),inf)<=0.05, ...
                'RR correction leaves the nominal IK corridor.');

            gTipNext = urFwdKin(qNext,c.robotType)*c.gtc;
            assert(gTipNext(3,4)>=c.boardZ-0.002, ...
                'RR correction moves pen below board plane.');

            T = max(0.25,2*norm(qNext-q,inf)/c.maxSpeed);
            ur.move_joints(qNext,T);
            pause(T+0.10);
            iterations = iterations+1;
        end

        if ~converged
            q = readJoints(ur,c);
            gst = urFwdKin(q,c.robotType);
            xi = getXi(FINV(gd)*gst);
            converged = norm(gst(1:3,4)-gd(1:3,4))<=c.positionTol/3 && ...
                        norm(xi(1:3))<=c.rotationTol/3 && ...
                        norm(q-Qref(:,k),inf)<=c.endpointTol;
        end
        assert(converged,'RR failed to converge. Stop and inspect robot.');
    end

    out.name = S.name;
    out.qEnd = readJoints(ur,c);
    out.iterations = iterations;
    out.minSigma = minSigma;
end


function validateJointPath(Q,c)
    assert(all(isfinite(Q),'all') && isreal(Q), ...
        'Joint path contains invalid values.');
    assert(all(Q>=c.limits(:,1) & Q<=c.limits(:,2),'all'), ...
        'Joint path violates joint limits.');
    if size(Q,2)>1
        assert(max(abs(diff(Q,1,2)),[],'all')<=0.100001, ...
            'Joint waypoint increment is too large.');
    end
    for k=1:size(Q,2)
        validateOneJoint(Q(:,k),c);
    end
end


function validateOneJoint(q,c)
    J = urBodyJacobian(q,c.robotType);
    assert(all(isfinite(J),'all') && min(svd(J))>=c.sigmaMin, ...
        'Waypoint is too close to a singularity.');
end


function Q = interpolateJoints(q0,q1,N)
    a = linspace(0,1,N);
    Q = q0(:)+(q1(:)-q0(:)).*a;
end


function q = readJoints(ur,c)
    q = ur.get_current_joints();
    q = q(:);
    assert(numel(q)==6 && isreal(q) && all(isfinite(q)), ...
        'Invalid robot joint feedback.');
    assert(all(q>=c.limits(:,1) & q<=c.limits(:,2)), ...
        'Measured joint state violates limits.');
    validateOneJoint(q,c);
end


function waitForJoints(ur,qTarget,c,timeout)
    t=tic;
    while toc(t)<timeout
        q=readJoints(ur,c);
        if norm(q-qTarget,inf)<=c.endpointTol
            return;
        end
        pause(0.1);
    end
    error('Robot did not reach the commanded joint endpoint.');
end


function plotCirclePlan(P)
    figure('Name','3 cm radius circle plan');
    plot3(P.tipPath(1,:),P.tipPath(2,:),P.tipPath(3,:), ...
        'LineWidth',1.5);
    hold on;
    plot3(P.circle(1,:),P.circle(2,:),P.circle(3,:), ...
        '--','LineWidth',1.5);
    scatter3(P.center(1),P.center(2),P.center(3),60,'filled');
    axis equal; grid on; view(3);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('Pen-tip trajectory: lift, approach, circle, lift, home');
    legend('Planned pen path','Circle drawing path','Circle center', ...
        'Location','best');
end
