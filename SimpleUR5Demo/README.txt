SIMPLE UR5e DEMO - copy the four .m files into FinalPush. No existing files are overwritten.
Uses current local pushConfig, planPushTask, executePushTask and course math/interface functions.
This is a simpler entry point, not a replacement of the tested motion backend.

1. With TA, manually teach a vertical contact on the lower-Y face of the cube, at a safe height. Current +Y contact at Y=348 mm is incompatible with board geometry.
2. In MATLAB, with robot stationary and the existing interface connected:
   qTeach=ur5e.get_current_joints(); qTeach=qTeach(:); save('DemoContact.mat','qTeach');
3. demoIK('PLAN'); demoRR('PLAN');  % no motion; inspect plots, physical geometry and direction
4. TA manually returns robot to the original home, restores ROS control and confirms geometry, clearance and controller readiness. Verify the bounded timed profile with a supervised short free-space test before full execution.
5. clear ur ur5e; resultIK=demoIK('ROBOT');
6. After successful IK, TA safely resets cube and verifies home and path again:
   resultRR=demoRR('ROBOT');

The existing backend retains physical approval prompts, tracking checks, cube measurement, return replanning and partial results. RR PLAN is an IK-based nominal geometric reference, not proof of RR convergence. No physical testing of these wrappers has been performed. Keep speed and tolerances unchanged. No automatic recovery after failure.
