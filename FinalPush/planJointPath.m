function result = planJointPath(qStart, qEnd, limits)

    robotType = 'ur5e';

    %% Part A: Parameters

    N = 201;

    singularityTolerance = 0.01;

    maxJointStep = 0.1;

    s = linspace(0,1,N);

    qStart = qStart(:);

    qEnd = qEnd(:);

    %% Part B: Initialize Results

    result.ok = false;

    result.reason = '';

    result.q = nan(6,N);

    result.G = nan(4,4,N);

    result.sigma = nan(1,N);

    result.jump = nan(1,N);

    %% Verify inputs

    if numel(qStart) ~= 6 || numel(qEnd) ~= 6 || ...
       ~isreal(qStart) || ~isreal(qEnd) || ...
       any(~isfinite(qStart)) || any(~isfinite(qEnd))

        result.reason = 'Invalid joint configurations';

        return;

    end

    if ~isequal(size(limits),[6 2]) || ...
       any(isnan(limits(:))) || ...
       any(limits(:,1) >= limits(:,2))

        result.reason = 'Invalid joint limits';

        return;

    end

    qPrevious = qStart;

    %% Part C: Generate and Verify Joint Path

    for i = 1:N

        %% C.1: Joint-space interpolation

        q = qStart + s(i)*(qEnd-qStart);

        %% C.2: Joint limits

        if any(q < limits(:,1)) || ...
           any(q > limits(:,2))

            result.reason = sprintf( ...
                'Joint limit violation at point %d',i);

            return;

        end

        %% C.3: Joint continuity

        deltaQ = q-qPrevious;

        if max(abs(deltaQ)) > maxJointStep

            result.reason = sprintf( ...
                'Large joint change at point %d',i);

            return;

        end

        %% C.4: Jacobian verification

        Jb = urBodyJacobian(q,robotType);

        if ~isreal(Jb) || any(~isfinite(Jb(:)))

            result.reason = sprintf( ...
                'Invalid Jacobian at point %d',i);

            return;

        end

        sigmaMin = min(svd(Jb));

        if ~isfinite(sigmaMin) || ...
                sigmaMin < singularityTolerance

            result.reason = sprintf( ...
                'Near singularity at point %d',i);

            return;

        end

        %% C.5: Elbow and wrist singularity crossings

        for j = [3,5]

            lowerAngle = min(qPrevious(j),q(j));

            upperAngle = max(qPrevious(j),q(j));

            if ceil(lowerAngle/pi) <= ...
                    floor(upperAngle/pi)

                result.reason = sprintf( ...
                    'Singularity crossing at point %d',i);

                return;

            end

        end

        %% C.6: Forward kinematics

        gst = urFwdKin(q,robotType);

        %% C.7: Store verified configuration

        result.q(:,i) = q;

        result.G(:,:,i) = gst;

        result.sigma(i) = sigmaMin;

        result.jump(i) = norm(deltaQ);

        qPrevious = q;

    end

    %% Part D: Complete Path Passed

    result.ok = true;

    result.reason = ...
        'Joint path passed sampled kinematic checks';

end