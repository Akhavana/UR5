function q = captureJoints(c)
% Read-only capture. TA must ensure the robot is stopped.
verifyPhysicalRobot();
assert(evalin('base','exist(''ur5e'',''var'')==1'),'Run setup(''ROBOT'') first.');
ur = evalin('base','ur5e');
q = ur.get_current_joints(); q=q(:);
validateJointConfig(q,c);
pause(0.25);
q2=ur.get_current_joints(); q2=q2(:);
validateJointConfig(q2,c);
assert(norm(q2-q,inf)<=c.endpointTol,'Robot moved during capture. Stop and retry.');
q=q2;
end
