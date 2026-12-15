function result = executePushTask(method,c,qTeach,ur,P,isSim)
% EXECUTEPUSHTASK
%
% Execute vertical pen shaft cube manipulation.
%
% Methods:
%   IK - Analytical inverse kinematics
%   RR - Resolved-rate control
%
% Execution environments:
%   isSim = true  : Professor's mock hardware simulation
%   isSim = false : Calibrated physical robot
%
% Physical task:
%   Push cube forward 30 mm using pen shaft.
%   Reposition above cube.
%   Push cube back to original position.
%   Return home.
%
% No pen-tip drawing contact.
% This program is not a certified collision avoidance
% or emergency stop system.

    %% 1. Initialize

    if nargin < 6
        isSim = false;
    end

    method = upper(char(method));

    assert(ismember(method,{'IK','RR'}), ...
        'Invalid control method.');

    %% 2. Verify execution environment

    if isSim

        [status,output] = system([ ...
            'bash -c "source /opt/ros/jazzy/setup.bash && ' ...
            'source ~/rdkdc_ws/install/setup.bash && ' ...
            'ros2 param get /ur_mid_control_node use_fake_hardware"']);

        assert(status==0 && ...
            contains(lower(output),'boolean value is: true'), ...
            'Mock hardware could not be verified.');

        disp('MOCK HARDWARE EXECUTION.');

    else

        assert(c.calibrated, ...
            'Physical calibration and TA approval required.');

        disp('PHYSICAL ROBOT EXECUTION.');

    end

    %% 3. Verify robot control mode

    assert(strcmp( ...
        ur.get_current_control_mode(),'Position'), ...
        'Position mode required.');

    %% 4. Verify initial home configuration

    qInitial = readq(ur,c);

    homeError = norm(qInitial-c.qHome(:),inf);

    fprintf('Initial home error: %.8f rad\n',homeError);

    assert(homeError<=c.endpointTol, ...
        'Robot must start from verified home.');

    assert(P.ok,'Nominal trajectory is invalid.');

    %% 5. Initialize experiment results

    result = struct();

    result.ok = false;

    result.method = method;

    result.isSimulation = isSim;

    result.cubePhysicallyMeasured = false;

    result.segments = {};

    result.nominal = P;
    result.config = c;

    result.completedSegments = 0;

    result.penForward = NaN;

    result.penReturn = NaN;

    result.cubeForward = NaN;

    result.cubeResidual = NaN;

    result.homeError = NaN;

    if ~isfolder(c.resultsDir), mkdir(c.resultsDir); end
    result.file = [tempname(c.resultsDir),'_push.mat'];

    save(result.file,'result');

    experimentTimer = tic;
    if isSim, updateScene(c,P,0); end

    try

        %% ==========================================
        % PART A: FIRST PUSH
        % ===========================================

        fprintf('\n====================================\n');
        fprintf('PART A: FIRST PUSH\n');
        fprintf('====================================\n');

        % Segment 1: Home to elevated start
        % Segment 2: Lower to first contact
        % Segment 3: First push

        for i = 1:3

            fprintf('\nSegment %d of 10\n',i);

            segmentResult = runSegment( ...
                P.segments(i),method,c,ur,isSim);

            result.segments{end+1} = segmentResult;

            result.completedSegments = ...
                result.completedSegments+1;

            save(result.file,'result');

        end

        %% 6. Measure first-push endpoint

        q = readq(ur,c);

        gst = urFwdKin(q,c.robotType);

        gsc = gst*c.gtc;

        p2 = gsc(1:3,4);

        result.p2Measured = p2;
        g1 = result.segments{2}.gEnd;
        result.p1Measured = g1(1:3,4);

        result.qAfterFirstPush = q;

        result.penForwardNominalReference = c.pushDirection'*(p2-P.points(:,1));
        result.penForward = c.pushDirection'*(p2-result.p1Measured);

        fprintf('\nMeasured forward pen travel: %.3f mm\n', ...
            1000*result.penForward);

        assert( ...
            abs(result.penForward-c.distance)<=c.cubeTol, ...
            'First pen travel outside tolerance.');

        %% 7. Obtain cube displacement

        if isSim

            % Mock hardware does not simulate cube physics.
            % Assume ideal contact solely for replanning.

            result.cubeForward = result.penForward;
            updateScene(c,P,result.cubeForward);

            fprintf('Assumed cube displacement: %.3f mm\n', ...
                1000*result.cubeForward);

            disp('Cube displacement is not physically measured.');

        else

            assert(strcmp(input([ ...
                'TA: cube remained upright, aligned and ' ...
                'touching shaft? YES: '],'s'),'YES'), ...
                'Stop and inspect cube.');

            mm = input( ...
                'Measured actual cube forward displacement (mm): ');

            assert(isnumeric(mm) && ...
                isscalar(mm) && ...
                isfinite(mm) && ...
                isreal(mm) && ...
                mm>0, ...
                'Invalid cube displacement.');

            result.cubeForward = mm/1000;

        end

        %% Check displacement before returning

        assert(abs(result.cubeForward-c.distance)<=c.cubeTol, ...
            'Cube displacement outside tolerance. Stop and inspect.');

        save(result.file,'result');

        %% ==========================================
        % PART B: FEEDBACK-BASED RETURN PLANNING
        % ===========================================

        fprintf('\n====================================\n');
        fprintf('PART B: RECALCULATE RETURN PATH\n');
        fprintf('====================================\n');

        % Use measured joint feedback and measured P2.
        %
        % Opposite shaft contact:
        % P3 = P2 + (cubeWidth + 2*shaftRadius)*u

        T = planPushTask( ...
            c,qTeach,q,p2,result.cubeForward);

        assert(T.ok,'Return trajectory planning failed.');

        result.returnPlan = T;

        fprintf('Feedback-adjusted task points:\n');

        disp(T.points);

        fprintf('Remaining segments: %d\n', ...
            numel(T.segments));

        %% Save and visualize updated return path

        save(result.file,'result');

        assignin('base','returnPreview',T);

        previewPlot(T);

        %% Approve return trajectory

        if isSim

            assert(strcmp(input([ ...
                'Review updated simulated return path. ' ...
                'Type APPROVE: '],'s'),'APPROVE'), ...
                'Return path cancelled.');

        else

            assert(strcmp(input([ ...
                'TA: review updated return path and ' ...
                'physical clearance. Type APPROVE: '], ...
                's'),'APPROVE'), ...
                'Return path not approved.');

        end

        %% ==========================================
        % PART C: EXECUTE RETURN TASK
        % ===========================================

        fprintf('\n====================================\n');
        fprintf('PART C: RETURN PUSH AND HOME\n');
        fprintf('====================================\n');

        for i = 1:numel(T.segments)

            fprintf('\nSegment %d of 10\n', ...
                result.completedSegments+1);

            segmentResult = runSegment( ...
                T.segments(i),method,c,ur,isSim);

            result.segments{end+1} = segmentResult;

            result.completedSegments = ...
                result.completedSegments+1;

            save(result.file,'result');

            %% Measure end of return push

            if strcmp(T.segments(i).name,'Return push')

                q = readq(ur,c);

                gst = urFwdKin(q,c.robotType);

                gsc = gst*c.gtc;

                result.p4Measured = gsc(1:3,4);
                g3 = result.segments{end-1}.gEnd;
                result.p3Measured = g3(1:3,4);

                result.penReturnNominalReference = -c.pushDirection'*(result.p4Measured-T.points(:,3));
                result.penReturn = -c.pushDirection'*(result.p4Measured-result.p3Measured);

                fprintf('\nMeasured return pen travel: %.3f mm\n', ...
                    1000*result.penReturn);

                assert(abs(result.penReturn- ...
                    result.cubeForward)<=c.cubeTol, ...
                    'Return pen travel outside tolerance.');

                %% Measure or infer cube residual

                if isSim

                    result.cubeResidual = abs(result.cubeForward-result.penReturn);
                    updateScene(c,P,result.cubeForward-result.penReturn);

                    fprintf('Inferred cube residual: %.3f mm\n', ...
                        1000*result.cubeResidual);

                else

                    mm = input([ ...
                        'Measured residual cube displacement ' ...
                        'from initial mark (mm, magnitude): ']);

                    assert(isnumeric(mm) && ...
                        isscalar(mm) && ...
                        isfinite(mm) && ...
                        isreal(mm) && ...
                        mm>=0, ...
                        'Invalid cube residual.');

                    result.cubeResidual = mm/1000;

                    result.cubePhysicallyMeasured = true;

                end

                save(result.file,'result');

            end

        end

        %% ==========================================
        % PART D: FINAL VERIFICATION
        % ===========================================

        qFinal = readq(ur,c);

        result.qFinal = qFinal;

        result.homeError = norm( ...
            qFinal-c.qHome(:),inf);

        result.totalTime = toc(experimentTimer);

        %% Calculate controller statistics

        result.totalIterations = 0;

        result.minimumSigma = inf;

        for i = 1:numel(result.segments)

            S = result.segments{i};

            result.totalIterations = ...
                result.totalIterations+S.iterations;

            result.minimumSigma = min( ...
                result.minimumSigma,S.minSigma);

        end

        %% Final acceptance

        result.ok = ...
            result.completedSegments==10 && ...
            result.homeError<=c.endpointTol && ...
            result.cubeResidual<=c.cubeTol && ...
            abs(result.penForward-c.distance)<=c.cubeTol && ...
            abs(result.penReturn-result.cubeForward)<=c.cubeTol;

        if ~isSim

            result.ok = result.ok && ...
                result.cubePhysicallyMeasured && ...
                abs(result.cubeForward-c.distance)<=c.cubeTol;

        end

        %% Final results

        fprintf('\n====================================\n');
        fprintf('FINAL PUSH TASK RESULTS\n');
        fprintf('====================================\n');

        fprintf('Method: %s\n',method);

        fprintf('Completed segments: %d / 10\n', ...
            result.completedSegments);

        fprintf('Forward pen travel: %.6f mm\n', ...
            1000*result.penForward);

        fprintf('Return pen travel: %.6f mm\n', ...
            1000*result.penReturn);

        if isSim

            fprintf('Assumed cube forward displacement: %.6f mm\n', ...
                1000*result.cubeForward);

            fprintf('Inferred cube residual: %.6f mm\n', ...
                1000*result.cubeResidual);

        else

            fprintf('Measured cube forward displacement: %.6f mm\n', ...
                1000*result.cubeForward);

            fprintf('Measured cube residual: %.6f mm\n', ...
                1000*result.cubeResidual);

        end

        fprintf('Final home error: %.8f rad\n', ...
            result.homeError);

        fprintf('Minimum recorded sigma: %.6f\n', ...
            result.minimumSigma);

        fprintf('RR iterations: %d\n', ...
            result.totalIterations);

        fprintf('Total experiment time: %.3f s\n', ...
            result.totalTime);

        fprintf('Task acceptance: %d\n',result.ok);

        if isSim

            disp('MOCK HARDWARE RESULTS ONLY.');

            disp('Actual cube motion was not simulated.');

        end

        %% Save results

        save(result.file,'result');

        fprintf('Results saved to:\n%s\n',result.file);

        %% Plot executed trajectory

        plotExecutedTrajectory(result,c);

    catch err

        %% Preserve partial results

        result.ok = false;

        result.reason = err.message;

        result.totalTime = toc(experimentTimer);

        save(result.file,'result');

        fprintf('\n====================================\n');
        fprintf('TASK INTERRUPTED\n');
        fprintf('====================================\n');

        fprintf('Reason: %s\n',err.message);

        fprintf('Completed segments: %d\n', ...
            result.completedSegments);

        fprintf('Partial results saved:\n%s\n', ...
            result.file);

        disp('No additional motion commands will be sent.');

        disp('Inspect robot state before attempting recovery.');

        % A previously published trajectory may still be active.
        % This catch block is not an emergency stop.

        rethrow(err);

    end

end


%% ==========================================
% LOCAL FUNCTION 1: Execute one segment
% ===========================================

function out = runSegment(S,method,c,ur,isSim)

    fprintf('\n====================================\n');
    fprintf('%s\n',S.name);
    fprintf('Motion type: %s\n',S.kind);
    fprintf('====================================\n');

    %% Approval before movement

    if isSim

        assert(strcmp(input( ...
            'Ready for simulated movement? Type GO: ', ...
            's'),'GO'), ...
            'Segment cancelled.');

    else

        assert(strcmp(input([ ...
            'TA: verify clearance, robot ready, ' ...
            'stop available. Type GO: '], ...
            's'),'GO'), ...
            'Segment cancelled.');

    end

    %% Verify measured starting configuration

    q = readq(ur,c);

    assert(norm(q-S.Q(:,1),inf)<=c.endpointTol, ...
        'Measured start differs from planned start.');

    out = struct();

    out.name = S.name;

    out.kind = S.kind;

    out.qHistory = q;

    out.iterations = 0;

    out.minSigma = min(svd( ...
        urBodyJacobian(q,c.robotType)));

    segmentTimer = tic;

    %% Select controller

    if strcmp(method,'RR') && ...
       strcmp(S.kind,'Cartesian')

        %% Resolved-rate control

        fprintf('Executing resolved-rate controller...\n');

        targetIndices = 2:size(S.G,3);
if isSim || strcmp(c.physicalRRProfile,'ADAPTIVE')
    targetIndices = selectRRTargets(S,c);
end
fprintf('RR execution targets: %d\n',numel(targetIndices));
for k = targetIndices

            gd = S.G(:,:,k);

            converged = false;

            for iter = 1:100

                %% Read feedback

                q = readq(ur,c);

                gst = urFwdKin(q,c.robotType);

                %% Calculate body pose error

                gerr = FINV(gd)*gst;

                xi = getXi(gerr);

                xi = xi(:);

                assert(numel(xi)==6 && ...
                    all(isfinite(xi)) && ...
                    isreal(xi), ...
                    'Invalid RR error twist.');

                %% Calculate endpoint error

                positionError = norm( ...
                    gst(1:3,4)-gd(1:3,4));

                rotationError = norm(xi(1:3));

                %% Check convergence

                if positionError<=c.positionTol/3 && ...
                   rotationError<=c.rotationTol/3 && ...
                   norm(q-S.Q(:,k),inf)<=c.endpointTol

                    converged = true;

                    break;

                end

                %% Body Jacobian

                Jb = urBodyJacobian(q,c.robotType);

                assert(all(isfinite(Jb(:))), ...
                    'Invalid body Jacobian.');

                sigma = min(svd(Jb));

                assert(sigma>=c.sigmaMin, ...
                    'RR configuration near singularity.');

                %% Resolved-rate correction
                %
                % delta_q = -K*Tstep*inverse(Jb)*xi
                %
                % Here K*Tstep = 0.5

                gain = 0.8;
if isSim
    gain = 0.9;
end
dq = -gain*(Jb\xi);

                assert(isreal(dq) && ...
                    all(isfinite(dq)), ...
                    'Invalid RR correction.');

                %% Limit correction magnitude

                dq = dq*min( ...
                    1,c.maxStep/max(norm(dq,inf),eps));

                qNext = q+dq;

                %% Screen proposed correction

                checkStep( ...
                    q,qNext,c,S.Q(:,k),gd);

                %% Execute correction

                sendStep(ur,q,qNext,c,isSim);

                qMeasured = readq(ur,c);

                out.qHistory(:,end+1) = qMeasured;

                out.iterations = out.iterations+1;

                out.minSigma = min( ...
                    out.minSigma, ...
                    min(svd(urBodyJacobian( ...
                    qMeasured,c.robotType))));

            end

            % Recheck after the last permitted correction.

            if ~converged

                q = readq(ur,c);

                g = urFwdKin(q,c.robotType);

                xi = getXi(FINV(gd)*g);

                converged = ...
                    norm(g(1:3,4)-gd(1:3,4)) ...
                        <=c.positionTol/3 && ...
                    norm(xi(1:3))<=c.rotationTol/3 && ...
                    norm(q-S.Q(:,k),inf)<=c.endpointTol;

            end

            assert(converged, ...
                'RR convergence failure. Stop and inspect.');

            if mod(k,20)==0 || k==size(S.G,3)

                fprintf('RR target %d / %d completed\n', ...
                    k,size(S.G,3));

            end

        end

    elseif isSim

        %% Timed IK / joint-space execution
        %
        % In mock hardware, send one timed trajectory
        % for the complete segment.

        fprintf('Executing timed joint trajectory...\n');

        out.qHistory = executeTimedSegment(S,c,ur);

    elseif strcmp(c.physicalIKProfile,'BOUNDED_TIMED') && ...
            (strcmp(method,'IK') || ...
            (strcmp(method,'RR') && strcmp(S.kind,'Joint')))
        for a = 1:10:size(S.Q,2)-1
            b = min(a+10,size(S.Q,2));
            B = S;
            B.Q = S.Q(:,a:b);
            B.G = S.G(:,:,a:b);
            fprintf('Executing block %d to %d...\n',a,b);
            H = executeTimedSegment(B,c,ur);
            out.qHistory = [out.qHistory,H];
        end

    else

        %% Supervised physical joint-space execution
        %
        % Keep the original stopped-step implementation
        % for initial physical testing.

        fprintf('Executing supervised joint steps...\n');

        for k = 2:size(S.Q,2)

            q = readq(ur,c);

            qNext = S.Q(:,k);

            assert(norm(q-S.Q(:,k-1),inf) ...
                <=c.endpointTol, ...
                'Joint tracking error. Stop.');

            checkStep( ...
                q,qNext,c,qNext,S.G(:,:,k));

            sendStep(ur,q,qNext,c);

            qMeasured = readq(ur,c);

            out.qHistory(:,end+1) = qMeasured;

            if mod(k,20)==0 || k==size(S.Q,2)

                fprintf('Joint waypoint %d / %d completed\n', ...
                    k,size(S.Q,2));

            end

        end

    end

    %% Verify final segment endpoint

    q = readq(ur,c);

    gd = S.G(:,:,end);

    gst = urFwdKin(q,c.robotType);

    out.jointError = norm(q-S.Q(:,end),inf);

    out.positionError = norm( ...
        gst(1:3,4)-gd(1:3,4));

    rotationDifference = ...
        gd(1:3,1:3)'*gst(1:3,1:3);

    cosAngle = (trace(rotationDifference)-1)/2;

    cosAngle = max(-1,min(1,cosAngle));

    out.rotationError = acos(cosAngle);

    assert(out.jointError<=c.endpointTol, ...
        'Segment joint endpoint error.');

    assert(out.positionError<=c.positionTol, ...
        'Segment Cartesian endpoint error.');

    assert(out.rotationError<=c.rotationTol, ...
        'Segment orientation error.');

    %% Save endpoint

    out.qEnd = q;

    out.gEnd = gst*c.gtc;

    out.qHistory(:,end+1) = q;

    %% Calculate recorded singularity margin

    for k = 1:size(out.qHistory,2)

        sigma = min(svd(urBodyJacobian( ...
            out.qHistory(:,k),c.robotType)));

        out.minSigma = min(out.minSigma,sigma);

    end

    out.executionTime = toc(segmentTimer);

    out.ok = true;

    fprintf('\nSegment completed successfully.\n');

    fprintf('Joint endpoint error: %.8f rad\n', ...
        out.jointError);

    fprintf('Cartesian endpoint error: %.6f mm\n', ...
        1000*out.positionError);

    fprintf('Orientation error: %.8f rad\n', ...
        out.rotationError);

    fprintf('Minimum recorded sigma: %.6f\n', ...
        out.minSigma);

    fprintf('Execution time: %.3f s\n', ...
        out.executionTime);

end


%% ==========================================
% LOCAL FUNCTION 2: Timed simulated trajectory
% ===========================================

function qHistory = executeTimedSegment(S,c,ur)

    Q = S.Q;

    N = size(Q,2);

    qStart = readq(ur,c);

    qHistory = qStart;

    if N<=1
        return;
    end

    assert(norm(qStart-Q(:,1),inf)<=c.endpointTol, ...
        'Trajectory starting configuration mismatch.');

    %% Verify every proposed interval before publishing

    fprintf('Checking %d joint waypoints...\n',N);

    checkStep( ...
        qStart,Q(:,1),c,Q(:,1),S.G(:,:,1));

    for k = 2:N

        checkStep( ...
            Q(:,k-1),Q(:,k), ...
            c,Q(:,k),S.G(:,:,k));

    end

    %% Calculate conservative waypoint timing

    % speed = min(c.maxSpeed,0.10);

    speed = c.maxSpeed;

    assert(speed>0 && isfinite(speed));

    maxIncrement = max(abs(diff(Q,1,2)),[],1);

    dt = max(0.05,2*maxIncrement/speed);

    %% Initial holding waypoint

    firstInterval = max( ...
        0.5,2*norm(Q(:,1)-qStart,inf)/speed);

    intervals = [firstInterval,dt];

    duration = sum(intervals);

    %% Verify interval speed

    allIncrements = diff([qStart,Q],1,2);

    jointVelocity = allIncrements./intervals;

    peakSpeed = max(abs(jointVelocity),[],'all');

    assert(peakSpeed<=speed, ...
        'Planned joint interval speed exceeded.');

    %% Send timed trajectory

    assert(strcmp( ...
        ur.get_current_control_mode(),'Position'), ...
        'Controller mode changed.');

    fprintf('Trajectory waypoints: %d\n',N);

    fprintf('Command duration: %.3f s\n',duration);

    fprintf('Maximum interval speed: %.6f rad/s\n', ...
        peakSpeed);

    ur.move_joints(Q,intervals);

    %% Collect measured feedback during motion

    timer = tic;

    while toc(timer)<duration

        qMeasured = readq(ur,c);

        qHistory(:,end+1) = qMeasured;

        pause(0.10);

    end

    %% Allow controller to settle

    timer = tic;

    settled = false;

    while toc(timer)<5

        qMeasured = readq(ur,c);

        qHistory(:,end+1) = qMeasured;

        if norm(qMeasured-Q(:,end),inf) ...
                <=c.endpointTol

            settled = true;

            break;

        end

        pause(0.10);

    end

    assert(settled, ...
        'Timed trajectory did not reach endpoint.');

end


%% ==========================================
% LOCAL FUNCTION 3: Read measured joint states
% ===========================================

function q = readq(ur,c)

    q = ur.get_current_joints();

    q = q(:);

    %% Validate feedback

    assert(numel(q)==6 && ...
        isreal(q) && ...
        all(isfinite(q)), ...
        'Invalid joint feedback.');

    %% Joint limits

    assert(all(q>=c.limits(:,1) & ...
               q<=c.limits(:,2)), ...
        'Measured joint limit violation.');

    %% Singularity check

    Jb = urBodyJacobian(q,c.robotType);

    assert(all(isfinite(Jb(:))), ...
        'Invalid measured Jacobian.');

    sigma = min(svd(Jb));

    assert(sigma>=c.sigmaMin, ...
        'Measured configuration near singularity.');

end


%% ==========================================
% LOCAL FUNCTION 4: Verify proposed correction
% ===========================================

function checkStep(q,qNext,c,qReference,gDesired)

    %% Validate proposed configuration

    assert(isreal(qNext) && ...
        all(isfinite(qNext)), ...
        'Invalid proposed configuration.');

    %% Limit individual joint increment

    assert(norm(qNext-q,inf)<=0.101, ...
        'Proposed joint increment too large.');

    %% Prevent elbow and wrist singularity crossings

    for j = [3,5]

        lowerAngle = min(q(j),qNext(j));

        upperAngle = max(q(j),qNext(j));

        assert( ...
            ceil(lowerAngle/pi)>floor(upperAngle/pi), ...
            'Proposed singularity crossing.');

    end

    %% Screen intermediate configurations

    for a = linspace(0,1,11)

        qTest = q+a*(qNext-q);

        %% Joint limits

        assert(all(qTest>=c.limits(:,1) & ...
                   qTest<=c.limits(:,2)), ...
            'Proposed joint limit violation.');

        %% Jacobian singularity margin

        Jb = urBodyJacobian(qTest,c.robotType);

        assert(all(isfinite(Jb(:))), ...
            'Invalid proposed Jacobian.');

        assert(min(svd(Jb))>=c.sigmaMin, ...
            'Proposed configuration near singularity.');

        %% Pen-tip height

        gst = urFwdKin(qTest,c.robotType);

        gsc = gst*c.gtc;

        assert(gsc(3,4)> ...
            c.boardZ+c.minTipHeight, ...
            'Proposed pen tip too low.');

    end

    %% Stay close to nominal joint trajectory

    assert(norm(qNext-qReference,inf)<=0.05, ...
        'Correction leaves nominal joint corridor.');

    %% Stay close to nominal Cartesian target

    gActual = urFwdKin(qNext,c.robotType)*c.gtc;

    gReference = gDesired*c.gtc;

    assert(norm(gActual(1:3,4)- ...
        gReference(1:3,4))<=0.006, ...
        'Correction leaves local Cartesian corridor.');

end


%% ==========================================
% LOCAL FUNCTION 5: Send one joint correction
% ===========================================

function sendStep(ur,q,qNext,c,isSim)
if nargin < 5
    isSim = false;
end

    %% Verify controller state

    assert(strcmp( ...
        ur.get_current_control_mode(),'Position'), ...
        'Controller mode changed.');

    %% Conservative timing

    minimumDuration = 0.25;
settlingPause = 0.10;
if isSim
    minimumDuration = 0.25;
    settlingPause = 0.10;
end
T = max(minimumDuration, ...
        2*norm(qNext-q,inf)/c.maxSpeed);

    %% Send command

    ur.move_joints(qNext,T);

    pause(T+settlingPause);

    %% Verify target was reached

    qMeasured = readq(ur,c);

    assert(norm(qMeasured-qNext,inf) ...
        <=c.endpointTol, ...
        'Command did not reach target.');

end


%% ==========================================
% LOCAL FUNCTION 6: Plot updated return plan
% ===========================================

function previewPlot(P)

    figure('Name','Feedback-adjusted return path');

    plot3( ...
        P.tip(1,:), ...
        P.tip(2,:), ...
        P.tip(3,:), ...
        'LineWidth',1.5);

    hold on;

    scatter3( ...
        P.points(1,:), ...
        P.points(2,:), ...
        P.points(3,:), ...
        60,'filled');

    axis equal;

    grid on;

    view(3);

    xlabel('X (m)');

    ylabel('Y (m)');

    zlabel('Z (m)');

    title('Feedback-adjusted vertical pen path');

end


%% ==========================================
% LOCAL FUNCTION 7: Plot executed trajectory
% ===========================================

function plotExecutedTrajectory(result,c)

    figure('Name','Executed vertical pen trajectory');

    hold on;

    %% Nominal desired trajectory

    plot3( ...
        result.nominal.tip(1,:), ...
        result.nominal.tip(2,:), ...
        result.nominal.tip(3,:), ...
        'k--','LineWidth',1.5, ...
        'DisplayName','Nominal trajectory');

    %% Recorded measured trajectory

    Pactual = [];

    for i = 1:numel(result.segments)

        Q = result.segments{i}.qHistory;

        for k = 1:size(Q,2)

            gst = urFwdKin(Q(:,k),c.robotType);

            gsc = gst*c.gtc;

            Pactual(:,end+1) = gsc(1:3,4);

        end

    end

    if ~isempty(Pactual)

        plot3( ...
            Pactual(1,:), ...
            Pactual(2,:), ...
            Pactual(3,:), ...
            'b','LineWidth',1.5, ...
            'DisplayName','Recorded trajectory');

    end

    %% Nominal task points

    scatter3( ...
        result.nominal.points(1,:), ...
        result.nominal.points(2,:), ...
        result.nominal.points(3,:), ...
        60,'r','filled', ...
        'DisplayName','Nominal task points');

    axis equal;

    grid on;

    view(3);

    xlabel('X (m)');

    ylabel('Y (m)');

    zlabel('Z (m)');

    title(sprintf( ...
        'Vertical pen shaft push - %s',result.method));

    legend('Location','best');

end

function indices = selectRRTargets(S,c)
% Select a subset of existing, verified Cartesian targets.
% Keep translation, orientation and joint changes bounded.

N = size(S.Q,2);
indices = [];
i = 1;

while i < N

    selected = i;

    for j = i+1:N

        g1 = S.G(:,:,i);
        g2 = S.G(:,:,j);

        p1 = g1*c.gtc;
        p2 = g2*c.gtc;

        tipDistance = norm(p2(1:3,4)-p1(1:3,4));
        toolDistance = norm(g2(1:3,4)-g1(1:3,4));

        R = g1(1:3,1:3)'*g2(1:3,1:3);
        angle = acos(max(-1,min(1,(trace(R)-1)/2)));

        jointDistance = norm(S.Q(:,j)-S.Q(:,i),inf);

        if tipDistance > 0.010 || ...
           toolDistance > 0.010 || ...
           angle > deg2rad(5) || ...
           jointDistance > 0.04
            break;
        end

        selected = j;

    end

    assert(selected>i, 'Adaptive RR target spacing exceeds limits; replan or use CONSERVATIVE.');
    indices(end+1) = selected;
    i = selected;

end

end

function updateScene(c,P,displacement)
    if ~c.sceneEnabled, return; end
    try
        visualizePushScene(c,P,displacement);
    catch err
        warning('Scene update failed (visualization only): %s',err.message);
    end
end
