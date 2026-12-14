function moveToTaughtHome(ur)
% Return the physical UR5e to Asma's taught home using course interface.
% Usage: moveToTaughtHome(ur5e) in FinalPush, with TA present.
% This is a new, untested hardware helper, not a collision checker.
% No changes to professor files, ROS settings, or calibration flag.

assert(nargin==1, 'Usage: moveToTaughtHome(ur5e) with the connected interface.');
c = pushConfig();
qHome = [1.30889809131622; -1.94902290920400; ...
         2.55794221559633; -2.29418387035512; ...
         -1.56250268617739; -0.196968857442037];
tol = min(c.endpointTol,0.001);
assert(strcmp(c.robotType,'ur5e'),'This helper is for UR5e only.');
assert(norm(c.qHome(:)-qHome,inf)<1e-9, ...
    'pushConfig home differs from the recorded home.');
assert(strcmp(getenv('ROS_DOMAIN_ID'),'6'), ...
    'Expected lab ROS domain 6; confirm the station with TA.');

cmd = ['env -u LD_LIBRARY_PATH -u LD_PRELOAD bash -c ' ...
    '''source /opt/ros/jazzy/setup.bash && ' ...
    'source ~/rdkdc_ws/install/setup.bash && ' ...
    'timeout 8s ros2 param get /ur_mid_control_node use_fake_hardware'''];
[status,output] = system(cmd);
disp(output);
assert(status==0 && contains(lower(output),'boolean value is: false'), ...
    'Physical hardware check failed. No movement sent.');
assert(strcmp(input('TA: correct physical robot, isolated ROS network, stationary robot? Type PHYSICAL: ','s'),'PHYSICAL'), ...
    'Cancelled.');
assert(strcmp(ur.get_current_control_mode(),'Position'), ...
    'Position control required; ask TA to restore ROS control.');

q0 = readChecked(ur,c);
pause(0.25);
assert(norm(readChecked(ur,c)-q0,inf)<=tol, ...
    'Robot is not stationary or feedback changed.');
H = planJointPath(q0,qHome,c.limits);
assert(H.ok,H.reason);
assert(all(H.sigma>=c.sigmaMin),'Path sigma threshold failed.');
assert(max(abs(diff(H.q,1,2)),[],'all')<=c.maxStep, ...
    'Path joint step threshold failed.');
assert(norm(H.q(:,end)-qHome,inf)<=tol,'Incorrect home endpoint.');

N = size(H.q,2);
p = zeros(3,N);
for k=1:N
    g = urFwdKin(H.q(:,k),c.robotType)*c.gtc;
    p(:,k) = 1000*g(1:3,4);
end
figure('Name','Taught home return preview');
plot3(p(1,:),p(2,:),p(3,:),'b-','LineWidth',2); hold on;
plot3(p(1,1),p(2,1),p(3,1),'ro','MarkerFaceColor','r');
plot3(p(1,end),p(2,end),p(3,end),'go','MarkerFaceColor','g');
grid on; axis equal; xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
legend('Marker path','Current','Home'); title('Marker path only - NOT collision verification');
drawnow;
fprintf('Waypoints: %d; minimum sigma: %.6f\n',N,min(H.sigma));
disp('Taught home (degrees):'); disp(rad2deg(qHome));
if norm(q0-qHome,inf)<=tol
    disp('Already at taught home. No movement sent.'); return;
end
fprintf(['TA must verify full robot/holder swept clearance and physical controller in free space.\n' ...
    'If uncertain, cancel and use the pendant. Keep stop controls accessible.\n' ...
    'Ctrl+C does not cancel a trajectory already sent.\n']);
assert(strcmp(input('TA approves THIS return path and supervised motion? Type MOVE_HOME: ','s'),'MOVE_HOME'), ...
    'Cancelled. No movement sent.');
assert(norm(readChecked(ur,c)-q0,inf)<=tol,'Start changed; rerun preview.');

% Match conservative stopped-step execution pattern in executePushTask.m.
speed = min(c.maxSpeed,0.10);
assert(isfinite(speed) && speed>0,'Invalid speed setting.');
for k=2:N
    q = readChecked(ur,c);
    assert(norm(q-H.q(:,k-1),inf)<=tol, ...
        'Tracking error before waypoint %d. No next command sent.',k);
    qNext = H.q(:,k);
    assert(norm(qNext-q,inf)<=c.maxStep,'Step too large.');
    for j=[3,5]
        assert(ceil(min(q(j),qNext(j))/pi)>floor(max(q(j),qNext(j))/pi), ...
            'Singularity crossing; no next command sent.');
    end
    for a=linspace(0,1,11)
        qt=q+a*(qNext-q);
        assert(all(qt>=c.limits(:,1) & qt<=c.limits(:,2)), 'Joint limit violation.');
        assert(min(svd(urBodyJacobian(qt,c.robotType)))>=c.sigmaMin, 'Near singularity.');
    end
    assert(strcmp(ur.get_current_control_mode(),'Position'),'Controller mode changed.');
    T=max(0.5,2*norm(qNext-q,inf)/speed);
    ur.move_joints(qNext,T);
    pause(T+0.25);
    % Allow additional settling without resending or relaxing tolerance.
    settleTimer=tic;
    qMeasured=readChecked(ur,c);
    while norm(qMeasured-qNext,inf)>tol && toc(settleTimer)<5
        pause(0.25);
        assert(strcmp(ur.get_current_control_mode(),'Position'),'Controller mode changed.');
        qMeasured=readChecked(ur,c);
    end
    fprintf('Waypoint %d tracking error: %.6f rad\n',k,norm(qMeasured-qNext,inf));
    assert(norm(qMeasured-qNext,inf)<=tol, ...
        'Tracking error after waypoint %d. No further commands sent; TA inspect robot.',k);
    if mod(k-1,20)==0 || k==N
        fprintf('Home path: %d/%d intervals reached\n',k-1,N-1);
    end
end
homeError=norm(readChecked(ur,c)-qHome,inf);
fprintf('Home error: %.6f rad\n',homeError);
assert(homeError<=tol,'Home tolerance not satisfied.');
disp('Taught home reached. No further motion commanded.');
end

function q=readChecked(ur,c)
% Course interface receive() can block; TA stop controls remain necessary.
q=ur.get_current_joints(); q=q(:);
assert(numel(q)==6 && isreal(q) && all(isfinite(q)),'Invalid joint feedback.');
assert(all(q>=c.limits(:,1) & q<=c.limits(:,2)),'Measured joint limits exceeded.');
J=urBodyJacobian(q,c.robotType);
assert(all(isfinite(J(:))) && min(svd(J))>=c.sigmaMin,'Measured near singularity.');
end