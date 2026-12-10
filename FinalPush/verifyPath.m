function result = verifyPath(G, qStart, limits)

    robotType = 'ur5e';

    poseTolerance = 1e-6;

    singularityTolerance = 0.01;

    N = size(G,3);

    %% Part A: Initialize Results

    result.ok = false;

    result.reason = '';

    result.q = nan(6,N);

    result.sigma = nan(1,N);

    result.jump = nan(1,N);

    result.error = nan(1,N);

    qPrevious = qStart(:);

    %% Part B: Verify Starting Configuration

    if numel(qPrevious) ~= 6

        result.reason = 'Expected six joint angles';

        return;

    end

    if ~isreal(qPrevious) || ...
       any(~isfinite(qPrevious)) || ...
       any(qPrevious < limits(:,1)) || ...
       any(qPrevious > limits(:,2))

        result.reason = 'Invalid starting configuration';

        return;

    end

    %% Part C: Evaluate Every Path Point

    for i = 1:N

        gd = G(:,:,i);

        %% C.1: Select Joint Configuration

        if i == 1

            % Preserve actual starting configuration
            q = qPrevious;

        else

            [q, found, reason] = selectFeasibleIK( ...
                gd, qPrevious, limits);

            if ~found

                result.reason = sprintf( ...
                    'Point %d: %s', i, reason);

                return;

            end

        end

        %% C.2: Verify Forward Kinematics

        g = urFwdKin(q, robotType);

        result.error(i) = norm(g - gd, 'fro');

        if ~isfinite(result.error(i)) || ...
                result.error(i) > poseTolerance

            result.reason = sprintf( ...
                'FK error at point %d', i);

            return;

        end

        %% C.3: Jacobian and Singular Values

        Jb = urBodyJacobian(q, robotType);

        result.sigma(i) = min(svd(Jb));

        if ~isfinite(result.sigma(i)) || ...
                result.sigma(i) < singularityTolerance

            result.reason = sprintf( ...
                'Near singularity at point %d', i);

            return;

        end

        %% C.4: Elbow and Wrist Singularity

        if any(abs(sin(q([3,5]))) < 1e-10)

            result.reason = sprintf( ...
                'Elbow or wrist singularity at point %d', i);

            return;

        end

        %% C.5: Store Valid Configuration

        result.q(:,i) = q;

        result.jump(i) = norm(q - qPrevious);

        qPrevious = q;

    end

    %% Part D: All Samples Passed

    result.ok = true;

    result.reason = 'Passed sampled kinematic checks';

end