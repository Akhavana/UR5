function finalerr = urRRcontrol(gdesired, K, ur, type)

    Tstep = 0.5;
    position_tol = 0.0001;       % 0.1 cm
    rotation_tol = deg2rad(2);  % 1 degrees
    singularity_tol = 0.01;
    max_iterations = 100;
    max_joint_step = 0.1;
    finalerr = -1;

    for k = 1:max_iterations

        %current joint configuration
        q = ur.get_current_joints();
        q = q(:);

        %FK
        gst = urFwdKin(q, type);

        % body Jacobian
        J = urBodyJacobian(q, type);

        %check singularity
        sigma_min = manipulability(J, 'sigmamin');
        if sigma_min < singularity_tol
            fprintf('ABORT: Near singularity.\n');

            fprintf('Minimum singular value: %.12e\n', ...
                sigma_min);

            finalerr = -1;
            return;

        end

        % error transformation
        gerr = FINV(gdesired) * gst;

        %unnormalized error twist
        xi = getXi(gerr);
        w = xi(1:3);
        v = xi(4:6);

        %errors
        position_error = norm( ...
            gdesired(1:3,4) - gst(1:3,4));

        rotation_error = norm(w);

        fprintf('\nIteration %d\n', k);

        fprintf('Position error: %.6f cm\n', ...
            100 * position_error);

        fprintf('Rotation error: %.6f deg\n', ...
            rad2deg(rotation_error));

        fprintf('Minimum singular value: %.6f\n', ...
            sigma_min);

        %convergence
        if norm(v) < position_tol && ...
           norm(w) < rotation_tol
            finalerr = 100 * position_error;
            fprintf('\nSUCCESS: Controller converged.\n');
            fprintf('Final position error: %.6f cm\n', ...
                finalerr);
            fprintf('Final rotation error: %.6f deg\n', ...
                rad2deg(rotation_error));
            return;

        end

        % Resolved-rate control equation
        delta_q = -K * Tstep * (J \ xi);
        if max(abs(delta_q)) > max_joint_step
            delta_q = delta_q * ...
                (max_joint_step / max(abs(delta_q)));
        end

        %next joint configuration
        qnext = q + delta_q;

        % next configuration singularity
        Jnext = urBodyJacobian(qnext, type);

        sigma_next = manipulability(Jnext, 'sigmamin');
        if sigma_next < singularity_tol
            fprintf('\nABORT: Next pose is near singularity.\n');
            fprintf('Next minimum singular value: %.12e\n', ...
                sigma_next);

            finalerr = -1;
            return;

        end

        %MOVEEE
        ur.move_joints(qnext, Tstep);
        pause(Tstep);

    end

    fprintf('\nFAILURE: Maximum iterations reached.\n');
    finalerr = -1;

end