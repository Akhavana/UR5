function result = demoRun(method,mode)
% Shared demo entry point. Existing validated planner/executor remain unchanged.
mode = upper(char(mode));
assert(ismember(mode,{'PLAN','ROBOT'}),'Use PLAN or ROBOT.');
[c,qTeach] = demoConfig();
P = planPushTask(c,qTeach);
assert(P.ok,'Planning failed.');
fprintf('%s demo: %d segments\n',method,numel(P.segments));
disp('P1 P2 P3 P4 (mm):'); disp(1000*P.points);
figure('Name',[method ' demo: nominal pen path']);
plot3(P.tip(1,:)*1000,P.tip(2,:)*1000,P.tip(3,:)*1000,'b-');
hold on; plot3(1000*P.points(1,:),1000*P.points(2,:),1000*P.points(3,:),'ro');
axis equal; grid on; xlabel('Base X (mm)'); ylabel('Base Y (mm)'); zlabel('Base Z (mm)');
for k=1:4, text(1000*P.points(1,k),1000*P.points(2,k),1000*P.points(3,k),sprintf('P%d',k)); end
result=P;
if strcmp(mode,'PLAN'), return; end
% Physical execution: retain the existing backend protections.
assert(c.calibrated,'TA must verify physical geometry/calibration first.');
setenv('ROS_DOMAIN_ID','6'); setenv('ROS_LOCALHOST_ONLY','1');
addpath('~/rdkdc_ws/src/rdkdc/ur5e_interface');
cmd = ['env -u LD_LIBRARY_PATH -u LD_PRELOAD bash -c ' ...
       '''source /opt/ros/jazzy/setup.bash; source ~/rdkdc_ws/install/setup.bash; ' ...
       'ros2 param get /ur_mid_control_node use_fake_hardware'''];
[status,out]=system(cmd); disp(out);
assert(status==0 && contains(lower(out),'boolean value is: false'),'Physical hardware not verified.');
ur = evalin('base','ur5e');

assert(strcmp(ur.get_current_control_mode(),'Position'), ...
    'Position control required.');
assert(strcmp(ur.get_current_control_mode(),'Position'),'Position control required.');
q=ur.get_current_joints();
assert(numel(q)==6 && all(isfinite(q(:))) && isreal(q),'Invalid feedback.');
assert(norm(q(:)-c.qHome(:),inf)<=c.endpointTol,'Return to verified home first.');
assert(strcmp(input('TA: verify complete swept clearance, calibration, external control and stop access. Type APPROVE: ','s'),'APPROVE'),'Cancelled.');
% Preserve physical tracking, actual cube measurement and return checks.
result=executePushTask(method,c,qTeach,ur,P,false);
save(['Demo_' method '_Results.mat'],'result');
end
