FINAL PUSH — downward pen, shaft side contact, 30 mm forward and return

Copy only the four .m files into FinalPush. Keep original 13 helpers.
From MATLAB in FinalPush: addpath(pwd); addpath('../Lab3','-end');
Run P=ur_project('IK','PLAN'); No robot interface instantiated.
Nominal home/geometry are from prior offline work; not physical calibration.
If a helper is missing, inspect the actual dependency rather than changing math.

RVIZ: in an isolated ROS domain with no physical driver, use course URDF
robot_state_publisher remapped from /joint_states to /finalpush_preview/joint_states.
Use the same ROS_DOMAIN_ID in MATLAB and RViz terminal. Set RViz RobotModel and
fixed frame to the course robot's base frame. Run ur_project('IK','RVIZ',qTeach).
No trajectory command is published in RVIZ mode. The publisher is preview only;
the separate state publisher and robot description must be configured by the lab.
RViz does not check collisions. Add the actual tool/cube to the visualization or
review them independently with TA. Preview returnPreview.Q after feedback replan
before approving the return. Do not run a competing state publisher on live TF.

LAB: with TA, measure actual gtc (including rotation/sign), shaft radius, tip
length, cube width/height, table/board coordinates, lowest holder surface, safe
joint limits, and pushing direction normal to cube face. Confirm shaft contact
height and all holder/link clearances, actual payload and tool mounting. Change
pushConfig.m accordingly. The initial teaching orientation must be within 2 deg
of vertical; planner aligns it exactly while retaining taught tip and yaw.
Teach home and initial contact: T=ur_project('IK','TEACH'); this hands back
control to pendant and reads two poses. It deliberately leaves pendant control.
Set c.qHome in pushConfig.m to T.qHome (not the interface's singular default).
TA manually return to home, verify safe path and restore ROS position control.
Run P=ur_project('IK','PLAN',T.qTeach); preview with isolated RViz. Both IK and RR
use same nominal plan; RR is feedback-based only on Cartesian segments, joint
transits shared. Actual RR corrections are not fully collision certified.
Only after complete actual clearance assessment and TA approval set calibrated
true. Use ur_project('IK','ROBOT',T.qTeach) or RR. Code asks approval per segment.
Mark cube initial position, measure actual forward and residual cube displacement.
Return path uses measured FK endpoint plus cube width+2r and measured cube travel.
If cube rotates or slips, stop. Do not automatically resume or return home after
failure. Use pendant/robot stop per TA procedure. The interface has no verified
cancel method and feedback receive can block; software checks are not a safety
system. This code is untested in MATLAB and not authorized for unsupervised use.
