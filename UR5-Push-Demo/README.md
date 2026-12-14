# UR5 Push Demo

JHU RDKDC | UR5e | 30 mm forward and return cube push | no pen rotation.

## 1. Setup

Open this folder in MATLAB. For offline paths: `setup`. On the physical lab PC:

```matlab
setup('ROBOT',6)    % use the TA-assigned ROS domain; 6 was our lab domain
showConfig
```

Requires the course ROS 2 Jazzy workspace (`~/rdkdc_ws/install/setup.bash`), running physical UR5e driver, MATLAB ROS Toolbox and Robotics System Toolbox. The original course interface is included unchanged. Use only under TA supervision; do not run against a different robot or unverified scene. No motion is commanded by setup.

## 2. Teach your contact (required for each new setup)

With the TA, use the teach pendant to position the vertical pen against the **near face** of the cube, between robot and cube, for a +Y push. The shaft must overlap the cube; keep pen tip and holder clear of the board/cube. Release controls and stop the robot. Run:

```matlab
teachContact
```

Type `YES` and, after reviewing the measurement and nominal plan, `SAVE`. It saves `DemoContact.mat` locally. Repeat this exact command whenever the TA changes the contact; no algorithm edits. A rejected plan leaves the previous calibration unchanged. If the setup has changed, do not execute using an old calibration. Check cube/pen dimensions, tool offset, board bounds and direction in **pushConfig.m** with the TA. All lengths there are in meters, angles in radians.

## 3. Return home and plan

The tested home is built in. After teaching, have the TA move the pen clear of the cube using the pendant before any joint-space recovery. Have the TA restore external control and verify the physical swept path:

```matlab
ur5e.switch_to_ros_control();
pause(2);
ur5e.activate_pos_control();
pause(2);
returnHome

demoIK('PLAN');
demoRR('PLAN');
```

`returnHome` asks for `MOVE_HOME` before any motion. PLAN mode previews the nominal path, sends no motion commands, and needs a saved contact. The TA must verify real clearance, including the full holder and arm, not just the plotted tip. If planning fails, do not proceed.

## 4. Run the experiment

Reset cube to its initial mark only while the robot is stopped and clear. Under TA approval:

```matlab
resultIK = demoIK('ROBOT');
```

Follow prompts (`APPROVE`, `GO`, `YES`) and enter actual cube measurements in **mm**. Verify contact before the return push. Stop if unexpected motion/contact occurs. After a completed run, verify home and reset the cube before the other method:

```matlab
resultRR = demoRR('ROBOT');
```

Use the pendant/controller stop for unsafe motion; MATLAB Ctrl+C alone does not guarantee the controller has stopped. Do not restart after an interrupted run until the TA confirms stationary robot and safe recovery. Do not clear `ur5e` between commands.

## Optional: change home

With the TA, position the stationary robot at a safe new home using the pendant, then:

```matlab
teachHome     % YES, then SAVE
showConfig
```

`resetHome` restores the original tested home (SAVE). Neither command moves the robot. Replan after any contact/home change. The same home is used by both demos and returnHome. The local MAT files and backups are excluded from Git; no old contact is shipped.

## Results and limitations

Results are saved in `results/` with unique run files plus latest IK/RR summaries. Original no-rotation IK completed 10/10 physical segments; pen travels 30.012 / 30.053 mm, cube residual 10 mm, task acceptance false. Do not claim full task success. The return-contact gap was suspected, not measured; no speculative correction is applied. RR uses adaptive Cartesian targets and bounded timed joint segments; full physical completion is not established. The clean package was statically reviewed, not run in MATLAB or on hardware. See `VALIDATION.md`.

The planner checks sampled kinematics, not certified collision avoidance. The TA must approve real geometry, clearances and each motion. Share only with authorized classmates in accordance with course rules; original course code attribution remains intact.
