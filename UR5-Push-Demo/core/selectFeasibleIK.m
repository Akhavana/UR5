function [qBest, found, reason] = ...
    selectFeasibleIK(gd, qPrevious, limits)

    robotType = 'ur5e';

    poseTolerance = 1e-6;

    singularityTolerance = 0.01; 

    maxJointStep = 0.1;

    qPrevious = qPrevious(:);

    %% Part A: Generate IK Candidates

    solutions = ur5InvKin(gd, robotType); 

    N = size(solutions,2);

    distances = inf(1,N);

    qBest = [];

    found = false;

    %% Part B: Diagnostic Counters

    validFK = 0;

    validLimits = 0;

    validContinuity = 0;

    validJacobian = 0;

    validCrossing = 0;

    %% Part C: Evaluate All IK Candidates

    for i = 1:N

        q = solutions(:,i);

        %% C.1: Valid Joint Values

        if ~isreal(q) || any(~isfinite(q))

            continue;

        end

        %% C.2: Forward Kinematics Verification

        g = urFwdKin(q, robotType);

        poseError = norm(g - gd, 'fro');

        if ~isfinite(poseError) || ...
                poseError > poseTolerance

            continue;

        end

        validFK = validFK + 1;

        kMin = ceil((limits(:,1) - q)/(2*pi));
        kMax = floor((limits(:,2) - q)/(2*pi));

        if any(kMin > kMax)
            continue;
        end

        k = round((qPrevious - q)/(2*pi));
        k = max(kMin, min(kMax, k));
        q = q + 2*pi*k;

        %% C.3: Joint Limits

        if any(q < limits(:,1)) || ...
           any(q > limits(:,2))

            continue;

        end

        validLimits = validLimits + 1;

        %% C.4: Joint Continuity

        deltaQ = q - qPrevious;

        if max(abs(deltaQ)) > maxJointStep

            continue;

        end

        validContinuity = validContinuity + 1;

        %% C.5: Jacobian Singularity

        Jb = urBodyJacobian(q, robotType);

        sigma = min(svd(Jb));

        if ~isfinite(sigma) || ...
                sigma < singularityTolerance

            continue;

        end

        validJacobian = validJacobian + 1;

        %% C.6: Elbow and Wrist Singularity Crossings

        crossing = false;

        for j = [3,5]

            lowerAngle = min(qPrevious(j), q(j));

            upperAngle = max(qPrevious(j), q(j));

            % Does the interval contain k*pi?
            if ceil(lowerAngle/pi) <= floor(upperAngle/pi)

                crossing = true;

            end

        end

        if crossing

            continue;

        end

        validCrossing = validCrossing + 1;

        %% C.7: Distance From Previous Configuration

        distances(i) = norm(deltaQ);
        solutions(:,i) = q;

    end

    %% Part D: Select Closest Feasible Candidate

    [minDistance, bestIndex] = min(distances);

    if isfinite(minDistance)

        qBest = solutions(:,bestIndex);

        found = true;

        reason = 'Valid feasible IK solution';

    else

        reason = sprintf( ...
            ['No feasible IK: FK=%d, Limits=%d, ' ...
             'Continuity=%d, Jacobian=%d, Crossing=%d'], ...
             validFK, ...
             validLimits, ...
             validContinuity, ...
             validJacobian, ...
             validCrossing);

    end

end
