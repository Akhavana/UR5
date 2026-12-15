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



## 5. Extra Credit: Rectangle Drawing Using Inverse Kinematics
the commands in order: 
1. position the pin tip approx 10 mm above the board at the desired corner/location and run `teachRectangle` then enter YES and SAVE

2. preview traj `demoRectangleIK('PLAN',0.030,0.020)`
then run `ur5e.switch_to_ros_control();
pause(2);
ur5e.activate_pos_control();
pause(2);
demoRectangleIK('ROBOT',0.030,0.020)` this verifies the traj

3. then reposition the pen tip to board and run `teachRectangle
demoRectangleIK('PLAN',0.030,0.020)`

4. after verifying, run `ur5e.switch_to_ros_control();
pause(2);
ur5e.activate_pos_control();
pause(2);
demoRectangleIK('ROBOT',0.030,0.020)`

5. when the drawing is complete run `returnHome`

### 5.1 Setup

Add `teachRectangle.m` and `demoRectangleIK.m` to the project folder. The remaining project files can stay unchanged.

Initialize the robot:

```matlab
setup('ROBOT',6)
```

### 5.2 Teach the Starting Corner

Using the teach pendant, position the pen vertically at the first corner of the rectangle. For the initial test, position the pen approximately 10 mm above the board.

With the robot stationary, run:

```matlab
teachRectangle
```

Type `YES` and `SAVE` when prompted. The starting configuration is saved in `RectangleContact.mat`.

Only one corner needs to be taught. The remaining corners are calculated automatically.

### 5.3 Plan the Rectangle

```matlab
P = demoRectangleIK('PLAN',0.030,0.020);
```

This generates a 30 mm × 20 mm rectangle trajectory without moving the robot.

The planner:
- Calculates the initial pen tip position using forward kinematics.
- Generates the four rectangle corners.
- Interpolates straight Cartesian paths between the corners.
- Calculates joint configurations using inverse kinematics.
- Checks joint limits, singularities, and joint continuity.
- Maintains constant pen height and orientation.

Review the plotted trajectory before execution.

### 5.4 Test Above the Board

Keep the robot at the taught starting configuration. restore ROS position control:

```matlab
ur5e.switch_to_ros_control();
pause(2);

ur5e.activate_pos_control();
pause(2);

P = demoRectangleIK('ROBOT',0.030,0.020);
```

Type `APPROVE` after verifying clearance.

### 5.5 Draw the Rectangle

position the pen at the drawing surface using the lab-approved contact procedure.

Record the new starting configuration and replan:

```matlab
teachRectangle

P = demoRectangleIK('PLAN',0.030,0.020);
```

Restore ROS position control and execute:

```matlab
ur5e.switch_to_ros_control();
pause(2);

ur5e.activate_pos_control();
pause(2);

P = demoRectangleIK('ROBOT',0.030,0.020);
```

The robot draws the four sides, returns to the first corner, and lifts the pen by 10 mm.

After verifying clearance, return home:

```matlab
returnHome
```

### 5.6 Change Rectangle Dimensions

The rectangle dimensions are specified in meters:

```matlab
demoRectangleIK('PLAN',L,W);
```

- `L`: Length along the base X-axis.
- `W`: Width along the base Y-axis.

Replan before executing whenever the dimensions or starting configuration change.



c = pushConfig();

gst = urFwdKin(q(:),c.robotType);

disp('Configured board Z (mm):')
disp(1000*c.boardZ)

disp('Tool offset (mm):')
disp(1000*c.gtc(1:3,4))

disp('Robot tool0 position (mm):')
disp(1000*gst(1:3,4))

>> disp('Robot tool0 position (mm):')
Robot tool0 position (mm):
>> disp(1000*gst(1:3, 4))
  106.9618
  413.8721
  104.5424

>> disp('Configured board Z (mm):')
Configured board Z (mm):
>> disp(1000*c.boardZ)
     5

>> disp('Tool offset (mm):')
Tool offset (mm):
>> disp(1000*c.gtc(1:3,4))
   49.0000
         0
  122.2800

