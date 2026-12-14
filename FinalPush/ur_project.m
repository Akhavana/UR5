function result = ur_project(method,mode,qTeach)
% UR_PROJECT - Vertical pen shaft cube manipulation.
%
% Task:
%   1. Start from home.
%   2. Approach cube with pen pointing downward.
%   3. Push cube 30 mm using the side of pen shaft.
%   4. Lift and reposition to opposite side.
%   5. Push cube back to original position.
%   6. Return home.
%
% Methods:
%   IK - Analytical inverse kinematics.
%   RR - Resolved-rate control.
%
% Modes:
%   PLAN  - Offline planning, no robot motion.
%   SIM   - Professor's mock-hardware simulation.
%   RVIZ  - Visualization-only joint-state publishing.
%   TEACH - Manually record home and contact configurations.
%   ROBOT - Calibrated, TA-supervised physical execution.
%
% Examples:
%   P = ur_project('IK','PLAN');
%   P = ur_project('RR','PLAN');
%   resultIK = ur_project('IK','SIM');
%   resultRR = ur_project('RR','SIM');
%   T = ur_project('IK','TEACH');
%   resultIK = ur_project('IK','ROBOT',T.qTeach);

    %% 1. Initialize
    setenv("ROS_DOMAIN_ID","6");
    setenv("ROS_LOCALHOST_ONLY","1");

    addpath("~/rdkdc_ws/src/rdkdc/ur5e_interface");

    if nargin < 1
        method = 'IK';
    end

    if nargin < 2
        mode = 'PLAN';
    end

    method = upper(char(method));

    mode = upper(char(mode));

    assert(ismember(method,{'IK','RR'}), ...
        'Method must be IK or RR.');

    assert(ismember(mode, ...
        {'PLAN','TEACH','RVIZ','SIM','ROBOT'}), ...
        'Invalid operating mode.');

    c = pushConfig();

    fprintf('\n====================================\n');
    fprintf('UR5e VERTICAL PEN PUSH PROJECT\n');
    fprintf('====================================\n');

    fprintf('Method: %s\n',method);
    fprintf('Mode: %s\n',mode);

    %% 2. Manual teaching mode

    if strcmp(mode,'TEACH')
        verifyPhysicalEnvironment();

        assert(strcmp(input( ...
            'TA present and manual pendant control approved? YES: ', ...
            's'),'YES'), ...
            'Teaching cancelled.');

        ur = ur5_interface();

        assert(ur.switch_to_pendant_control(), ...
            'Pendant handover failed.');

        %% Record safe home

        input([ ...
            'With TA, manually position safe nonsingular HOME. ' ...
            'Press Enter when stationary.'],'s');

        qHome = ur.get_current_joints();

        qHome = qHome(:);

        %% Record initial shaft contact

        input([ ...
            'Manually teach shaft contact, pen DOWN, ' ...
            'tip above board. Press Enter when stationary.'],'s');

        qTeach = ur.get_current_joints();

        qTeach = qTeach(:);

        %% Validate measured configurations

        assert(numel(qHome)==6 && ...
               numel(qTeach)==6 && ...
               all(isfinite([qHome;qTeach])) && ...
               isreal([qHome;qTeach]), ...
               'Invalid taught configurations.');

        %% Save teaching results

        file = [tempname(pwd),'_teach.mat'];

        save(file,'qHome','qTeach');

        fprintf('\nTeaching results saved:\n%s\n',file);

        disp('Measured home configuration:');
        disp(qHome);

        disp('Measured initial contact configuration:');
        disp(qTeach);

        disp('Copy measured qHome into pushConfig.m.');

        disp(['Pendant control retained. TA must manually ' ...
              'return robot to verified home and restore ROS control.']);

        result = struct( ...
            'qHome',qHome, ...
            'qTeach',qTeach, ...
            'file',file);

        return;

    end

    %% 3. Generate nominal or measured task trajectory

    if nargin < 3 || isempty(qTeach)

        assert(~strcmp(mode,'ROBOT'), ...
            'Explicit measured qTeach required for physical execution.');

        %% Nominal pen orientation
        % Pen Z-axis points vertically downward.

        R = diag([1,-1,-1]);

        %% Nominal initial pen-tip reference position
        % Physical contact is with the pen shaft, not the tip.

        p1 = [
            0.190;
            0.250;
            0.070
        ];

        %% Desired tool0 transformation

        gsc = [
            R,p1;
            0 0 0 1
        ];

        gst = gsc*FINV(c.gtc);

        %% Calculate analytical IK solutions

        A = ur5InvKin(gst,c.robotType);

        %% Previously verified nominal reference

        ref = [
            -1.6013;
            -1.5843;
            -2.0358;
             2.0493;
            -1.5708;
             3.1111
        ];

        %% Rank candidate configurations

        order = 1:size(A,2);

        score = inf(size(order));

        for k = order

            if isreal(A(:,k)) && ...
               all(isfinite(A(:,k)))

                score(k) = norm(A(:,k)-ref);

            end

        end

        [~,order] = sort(score);

        found = false;

        %% Find complete feasible home-to-home trajectory

        for k = order

            try

                P = planPushTask(c,A(:,k));

                assert(P.ok,'Planner rejected candidate.');

                qTeach = A(:,k);

                found = true;

                fprintf('Selected nominal IK candidate: %d\n',k);

                break;

            catch err

                fprintf('Nominal candidate %d rejected: %s\n', ...
                    k,err.message);

            end

        end

        assert(found, ...
            'No nominal home-to-home path; inspect errors.');

    else

        %% Use manually taught configuration

        qTeach = qTeach(:);

        assert(numel(qTeach)==6 && ...
               all(isfinite(qTeach)) && ...
               isreal(qTeach), ...
               'Invalid taught joint configuration.');

        P = planPushTask(c,qTeach);

        assert(P.ok,'Taught trajectory planning failed.');

    end

    result = P;

    %% 4. Visualize planned trajectory

    figure('Name','Vertical Pen Shaft Push');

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

    for k = 1:size(P.points,2)

        text( ...
            P.points(1,k), ...
            P.points(2,k), ...
            P.points(3,k), ...
            sprintf(' P%d',k));

    end

    axis equal;

    grid on;

    view(3);

    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');

    title('Vertical Pen Shaft Push');

    %% Print planning summary

    disp('Task points [P1 P2 P3 P4]:');

    disp(P.points);

    fprintf('Planned segments: %d\n', ...
        numel(P.segments));

    fprintf('Kinematic samples: %d\n', ...
        size(P.Q,2));

    disp('Planned motion sequence:');

    disp({P.segments.name}');

    %% 5. Offline planning mode

    if strcmp(mode,'PLAN')

        disp('Kinematic planning only.');

        disp('No motion sent.');

        return;

    end

    %% 6. Visualization-only RViz preview

    if strcmp(mode,'RVIZ')

        node = ros2node('/finalpush_preview');

        pub = ros2publisher( ...
            node, ...
            '/finalpush_preview/joint_states', ...
            'sensor_msgs/JointState');

        msg = ros2message(pub);

        msg.name = {
            'shoulder_pan_joint'
            'shoulder_lift_joint'
            'elbow_joint'
            'wrist_1_joint'
            'wrist_2_joint'
            'wrist_3_joint'
        };

        pause(1);

        for k = 1:5:size(P.Q,2)

            msg.position = P.Q(:,k);

            msg.header.stamp = ros2time(node,'now');

            send(pub,msg);

            pause(0.05);

        end

        %% Publish final configuration

        msg.position = P.Q(:,end);

        msg.header.stamp = ros2time(node,'now');

        send(pub,msg);

        disp('RViz preview completed.');

        disp('No robot motion commands sent.');

        return;

    end

    %% ==========================================
    % 7. PROFESSOR'S MOCK-HARDWARE SIMULATION
    % ===========================================

    if strcmp(mode,'SIM')

        fprintf('\n====================================\n');
        fprintf('MOCK HARDWARE SIMULATION\n');
        fprintf('====================================\n');

        %% Verify fake hardware parameter

        [status,output] = system([ ...
            'bash -c "source /opt/ros/jazzy/setup.bash && ' ...
            'source ~/rdkdc_ws/install/setup.bash && ' ...
            'ros2 param get /ur_mid_control_node use_fake_hardware"']);

        disp(output);

        assert(status==0 && ...
            contains(lower(output),'boolean value is: true'), ...
            'Fake hardware could not be verified.');

        disp('Professor''s fake hardware mode verified.');

        %% Require explicit simulation confirmation

        assert(strcmp(input([ ...
            'Confirm physical robot disconnected and ' ...
            'ROS environment isolated. Type SIM: '], ...
            's'),'SIM'), ...
            'Simulation cancelled.');

        %% Connect to course simulation

        ur = ur5_interface();

        %% Verify position control

        assert(strcmp( ...
            ur.get_current_control_mode(),'Position'), ...
            'Position mode required.');

        %% Verify current robot configuration

        qCurrent = ur.get_current_joints();

        qCurrent = qCurrent(:);

        assert(numel(qCurrent)==6 && ...
               all(isfinite(qCurrent)) && ...
               isreal(qCurrent), ...
               'Invalid simulated joint feedback.');

        %% Require simulated robot to start at home

        homeError = norm(qCurrent-c.qHome(:),inf);

        fprintf('Initial home error: %.8f rad\n',homeError);

        assert(homeError<=c.endpointTol, ...
            'Simulated robot is not at nominal home.');

        %% Execute complete task

        result = executePushTask( ...
            method,c,qTeach,ur,P,true);

        fprintf('\n====================================\n');
        fprintf('SIMULATION EXECUTION FINISHED\n');
        fprintf('====================================\n');

        disp('Mock hardware results only.');

        disp('Actual cube motion was not simulated.');

        return;

    end

    %% ==========================================
    % 8. PHYSICAL ROBOT EXECUTION
    % ===========================================

    assert(strcmp(mode,'ROBOT'), ...
        'Unexpected execution mode.');

    fprintf('\n====================================\n');
    fprintf('PHYSICAL ROBOT MODE\n');
    fprintf('====================================\n');

    verifyPhysicalEnvironment();
    %% Require actual physical calibration

    assert(c.calibrated,[ ...
        'Set calibrated=true only after TA verifies actual ' ...
        'dimensions, frames, board, limits and home.']);

    assert(ismember(c.physicalIKProfile,{'CONSERVATIVE','BOUNDED_TIMED'}));
    assert(ismember(c.physicalRRProfile,{'CONSERVATIVE','ADAPTIVE'}));
    fprintf('Physical IK profile: %s\n',c.physicalIKProfile);
    fprintf('Physical RR profile: %s\n',c.physicalRRProfile);
    if (strcmp(method,'IK') && strcmp(c.physicalIKProfile,'BOUNDED_TIMED')) || ...
       (strcmp(method,'RR') && strcmp(c.physicalRRProfile,'ADAPTIVE'))
        assert(strcmp(input('TA: selected profile already validated in free space? Type VALIDATED: ','s'),'VALIDATED'),'Profile not approved.');
    end
    %% Require physical safety approval

    assert(strcmp(input([ ...
        'TA: full path including tool and cube reviewed, ' ...
        'physical safety verified? APPROVE: '], ...
        's'),'APPROVE'), ...
        'Physical execution not approved.');

    %% Connect to robot

    ur = ur5_interface();

    %% Verify position control

    assert(strcmp( ...
        ur.get_current_control_mode(),'Position'), ...
        'Restore ROS position control under TA supervision.');

    %% Execute physical task

    result = executePushTask( ...
        method,c,qTeach,ur,P);

end
% function verifyPhysicalEnvironment()
%     [status,output] = system(['bash -c "source /opt/ros/jazzy/setup.bash && ' ...
%         'source ~/rdkdc_ws/install/setup.bash && ' ...
%         'timeout 8s ros2 param get /ur_mid_control_node use_fake_hardware"']);
%     assert(status==0 && contains(lower(output),'boolean value is: false'), ...
%         'Physical environment not verified. Check with TA.');
%     assert(strcmp(input('TA: correct physical robot and isolated ROS network verified? Type PHYSICAL: ','s'),'PHYSICAL'),'Cancelled.');
% end

function verifyPhysicalEnvironment()

cmd = [ ...
    'env -u LD_LIBRARY_PATH -u LD_PRELOAD bash -c ' ...
    '''source /opt/ros/jazzy/setup.bash; ' ...
    'source ~/rdkdc_ws/install/setup.bash; ' ...
    'ros2 param get /ur_mid_control_node use_fake_hardware'''];

[status,output] = system(cmd);

assert(status == 0 && ...
    contains(lower(output),'boolean value is: false'), ...
    'Physical environment not verified. Check with TA.');

end