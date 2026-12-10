# UR5e Final Project — Vertical Pen-Shaft Cube Manipulation

**Course:** EN.530.646 — Robot Devices, Kinematics, Dynamics, and Control (Fall 2026)  
**Project folder:** `FinalPush/` | **Team branch:** `project`  
**Baseline:** December 9, 2026 — IK and RR mock-hardware regression tests passed; physical validation pending.

## 1. Project objective

Move a cube horizontally by 30 mm using the side of a vertically downward-pointing pen shaft mounted on a UR5e. Lift the tool clear of the cube, move to the opposite side, rotate the holder by 180 degrees about the vertical axis, push the cube back to its original position, and return the robot to its taught home configuration.

We implement and compare two methods:

- **IK (analytical inverse kinematics):** compute joint configurations for desired Cartesian poses, then execute a joint-position trajectory.
- **RR (resolved-rate control):** use measured joint configurations, forward kinematics and the body Jacobian to iteratively correct Cartesian pose error through small joint-position increments.

The intended contact is the cylindrical **shaft**, not the pen tip. The pen tip must remain above the board. The pen points down during Cartesian manipulation; its orientation during joint-space transitions depends on the planned joint path.

The validated simulation uses the professor's ROS2 Jazzy mock-hardware environment and RViz. It does **not** simulate forces, friction, cube dynamics or physical collisions. The displayed cube is an illustrative marker.

> **Physical testing gate:** Do not enable physical execution until the TA has verified the actual robot, tool geometry, calibration, safe limits, workspace, clearances, pendant/stop controls and controller behavior. Keep `c.calibrated = false` by default. Do not modify professor-provided files or use the nominal mock-hardware home as a physical home without teaching and approval.

## 2. System architecture and workflow

```mermaid
flowchart TD
    A[pushConfig: geometry and settings] --> B[ur_project: choose method and mode]
    B --> C[Nominal example or taught contact pose]
    C --> D[planPushTask: nominal 10-segment plan]
    D --> E[Analytical IK and kinematic screening]
    E --> F{Mode}
    F -->|PLAN| G[Plot and inspect; no motion]
    F -->|RVIZ| H[Visualization-only joint states]
    F -->|SIM or approved ROBOT| I[executePushTask]
    I --> J[Segments 1–3: approach and first push]
    J --> K[Read joints and calculate actual pen pose]
    K --> L[Cube travel: assumed in SIM; measured on robot]
    L --> M[Replan remaining 7 segments]
    M --> N[Review and approve return path]
    N --> O[Segments 4–10: reposition, return push, home]
    O --> P[Acceptance checks and saved MAT results]
    I -.-> Q[ur5_interface: ROS2 joint commands and feedback]
    I -.-> R[visualizePushScene: illustrative RViz markers in SIM]
```

**Separation of responsibilities:** the planner creates the full reference trajectory, the executor sends commands and checks feedback, the professor's interface handles ROS2 communication, and the scene publisher only renders markers. Both IK and RR use the same analytical-IK-based reference planning and screening; RR does not use the analytical joint targets as its Cartesian correction law.

### Motion sequence

| # | Segment | Reference motion | Purpose |
|---:|---|---|---|
| 1 | Home to elevated start | Joint | Approach from taught home |
| 2 | Lower to first contact | Cartesian | Bring shaft to first cube face |
| 3 | First push | Cartesian | Move forward 30 mm |
| 4 | Lift after first push | Cartesian | Clear cube |
| 5 | Translate above cube | Cartesian | Reach opposite side |
| 6 | Rotate holder above cube | Cartesian | Change yaw by 180 degrees while pen remains down |
| 7 | Lower to opposite contact | Cartesian | Contact opposite face |
| 8 | Return push | Cartesian | Push cube back |
| 9 | Final lift | Cartesian | Clear cube again |
| 10 | Return home | Joint | Finish at original home |

After segment 3, the executor replans segments 4–10 using measured joint feedback, computed pen position and cube displacement. Review the updated plan before continuing.

## 3. Files and functions

The `FinalPush` folder contains 18 MATLAB source files. Keep them together and use this folder as the MATLAB current directory. The static dependency check on the team copy passed for all 18 files.

| File | Role / main function |
|---|---|
| `ur_project.m` | `ur_project(method,mode,qTeach)` — public entry point; selects mode, generates plans, plots points, handles teaching, checks environment and invokes execution. |
| `pushConfig.m` | `pushConfig()` — returns structure `c` with robot type, TCP transform, board/cube dimensions, direction, joint limits, tolerances, home and execution profiles. |
| `planPushTask.m` | `planPushTask(c,qTeach)` — constructs full nominal plan. Optional arguments `(c,qTeach,qMeasured,p2Measured,returnDistance)` construct feedback-adjusted tail. |
| `executePushTask.m` | `executePushTask(method,c,qTeach,ur,P,isSim)` — executes segments, calculates pen travel, obtains cube displacement, replans and logs results. `isSim` defaults to false when omitted. Use the public entry point rather than calling this directly. |
| `visualizePushScene.m` | `visualizePushScene(c,P,cubeDisplacement)` — publishes board, wall, cube, reference cube, pen/holder and arrow markers; no robot movement commands. |
| `createCartesianPath.m` | Generates desired Cartesian pose samples between pen reference points, accounting for the tool transform. |
| `planJointPath.m` | Generates a sampled joint-space path between configurations with associated FK poses. |
| `selectFeasibleIK.m` | Selects feasible analytical IK solutions, maintaining continuity with the reference joint configuration. |
| `verifyPath.m` | Verifies sampled Cartesian paths using feasible IK solutions and returns a joint reference sequence. |
| `ur5_interface.m` | Professor's ROS2 MATLAB interface; reads joint states and TF, publishes joint position/velocity commands and handles controller/pendant handover. Preserve unchanged. |
| `urFwdKin.m` | `urFwdKin(q,robotType)` — flange/tool0 forward kinematics. |
| `ur5InvKin.m` | `ur5InvKin(g,robotType)` — analytical inverse kinematics; returns candidate joint solutions. |
| `urBodyJacobian.m` | `urBodyJacobian(q,robotType)` — body Jacobian for RR and singularity screening. |
| `getXi.m` | `getXi(g)` — extracts exponential-coordinate error twist; angular components first, linear components second. |
| `FINV.m` | `FINV(g)` — inverse of homogeneous rigid transformation. |
| `DH.m` | DH transformation helper. |
| `ROTX.m` | Rotation about X helper. |
| `ROTZ.m` | Rotation about Z helper. |

Other useful files, if copied into the repository:

- `FinalPush_Environment.rviz`: saved RViz display configuration.
- `IK_Simulation_Validated_Final.mat`, `RR_Simulation_Validated_Final.mat`, `Final_Validated_Comparison.mat`: validated results.
- `IK_Final_Trajectory.png`, `RR_Final_Trajectory.png`: trajectory figures.
- `README.txt`: earlier setup notes, if retained. This README describes the newer validated baseline.

The old `executeRR.m`, development installers, backups and Gazebo experiments are not required by the current entry point. Preserve originals outside this folder. Do not redistribute restricted course files outside the authorized private team repository.

### Important internal functions

| Parent file | Function | Responsibility |
|---|---|---|
| `planPushTask.m` | `nearestIK` | Find a feasible IK configuration near the taught/reference pose. |
| | `cart`, `solve` | Build Cartesian targets and solve/verify corresponding joint paths. |
| | `joint`, `pack`, `rz` | Build joint segments, package segment data, generate vertical-axis rotations. |
| `executePushTask.m` | `runSegment` | Approve, execute and verify each segment. |
| | `executeTimedSegment` | Send timed joint waypoints and record feedback. |
| | `selectRRTargets` | Adaptively select fewer execution targets from the dense reference path. |
| | `readq`, `checkStep` | Validate feedback and screen proposed joint increments. |
| | `sendStep` | Command one position increment and verify its endpoint. |
| | `previewPlot`, `plotExecutedTrajectory` | Visualize return plan and recorded trajectory. |
| | `updateScene` | Update illustrative cube marker, with warning on visualization failure. |
| `ur_project.m` | `verifyPhysicalEnvironment` | Require course node to report non-fake hardware and require TA confirmation of the physical environment. |

## 4. Mathematical model

### Frames and forward kinematics

- `s`: robot base frame (`base_link`), in which task points and push direction are expressed.
- `t`: robot tool frame (`tool0`).
- `c`: pen-tip reference frame, whose positive Z axis follows the pen toward its tip.
- `q`: six joint angles in radians.

The actual pen pose is calculated from joint feedback:

$$g_{sc}(q)=g_{st}(q)g_{tc}.$$

`g_st = urFwdKin(q,c.robotType)`; `c.gtc` is the fixed calibrated transform that maps pen-frame coordinates into tool-frame coordinates. The pen reference position is the translation column of `g_sc`. To solve flange IK for a desired pen pose, use

$$g_{st,d}=g_{sc,d}g_{tc}^{-1}.$$

The simulation assumes a tool translation of `[0.049; 0; 0.12228]` metres and identity relative orientation. These are **nominal**, not verified hardware calibration.

### Push geometry

Let `u` be a horizontal unit vector normal to the first cube face and pointing into the cube, `d = 0.030 m`, `L` the cube width, and `r` the shaft radius.

$$p_2=p_1+du,\qquad p_3=p_2+(L+2r)u,\qquad p_4=p_3-du.$$

`p1`–`p4` are pen-tip **reference** positions at the shaft-contact poses; they are not the physical contact locations on the shaft. The formula assumes the cube stays upright and aligned, translates along `u`, and remains in contact with the shaft. During physical execution the return distance is the measured cube displacement, and the opposite-side point uses the measured first-push pen endpoint. The planner rejects excessive off-axis endpoint displacement or disagreement between pen and cube travel.

Nominal example (mm):

```text
Top view, +X to the right, y = 250 mm throughout

Forward:  P1 (190) ---> P2 (220)      [cube moves +30 mm]
Return:                         P4 (340) <--- P3 (370)

All four reference points have z = 70 mm.
The intervening lift/translate/rotate motions occur above the cube.
```

The nominal elevated tip height is `boardZ + cubeHeight + liftClearance = 185 mm`. This is a tip-clearance target, not proof of clearance for the holder or arm.

## 5. IK and RR: how they work

### Analytical inverse kinematics (IK)

1. Generate desired pen pose samples and convert them to desired tool0 poses.
2. Find analytical IK candidates for each pose using `ur5InvKin`.
3. Select a continuous feasible joint branch near the previous configuration; screen joint limits, singularity margin and tip height.
4. Execute the resulting joint-position reference path with the professor's `move_joints` interface.
5. Verify measured joint and Cartesian endpoints and replan after the first push.

In simulation, a timed multi-waypoint trajectory is sent per segment. Conservative physical IK uses stopped joint increments; the optional bounded-timed physical profile sends shorter blocks (up to ten planned intervals) with approval. Only the simulation timing has been validated.

### Resolved-rate control (RR)

For each selected desired Cartesian target `gd`, read the current joint configuration `q`, compute `g = urFwdKin(q,...)` and the body Jacobian `Jb`. The implemented error convention and correction are:

$$g_e=g_d^{-1}g,\qquad \xi=\log(g_e)^\vee,$$
$$\Delta q=-\alpha J_b(q)^{-1}\xi,\qquad q_{next}=q+\Delta q.$$

In MATLAB the solve is `dq = -gain*(Jb\xi)` (not an explicit matrix inverse). `gain` is an effective discrete correction gain. The pose error is used locally; the controller iterates until position, orientation and joint-reference tolerances are satisfied.

Each correction is bounded by `c.maxStep`, screened, sent as a small **position** command and checked using feedback. The code does not stream continuous joint velocities. Joint-space segments 1 and 10 use joint-position execution for both methods. Both methods also use feedback for endpoint verification and return replanning.

| Setting | Mock RR | Default physical RR |
|---|---:|---:|
| Effective correction gain | 0.9 | 0.5 |
| Target selection | Adaptive | Dense |
| Minimum command duration | 0.25 s | 0.5 s |
| Additional settling pause | 0.10 s | 0.25 s |
| Correction limit | 0.035 rad | 0.035 rad |

The optional `ADAPTIVE` physical profile selects fewer targets but retains conservative gain and timing. Adaptive selection considers tip/tool translation, rotation and joint displacement. The nominal simulation retained 927 total planning samples but selected 260 Cartesian execution targets instead of 517. A full RR run used 610 correction commands.

## 6. Setup on a Wyman lab PC

Use the course's Lab 0 instructions and the TA's assigned station. A Wyman workstation is preconfigured with Linux; do not reinstall the OS. For a personal computer follow the separate Lab 0 instructions. MATLAB, ROS Toolbox, Robotics System Toolbox (course recommendation), ROS2 Jazzy and the RDKDC workspace are needed.

**Ubuntu terminal:** download and extract Lab 0 from Canvas. In the folder containing the Wyman script run:

```bash
chmod 755 rdkdc_wyman_jazzy.sh
./rdkdc_wyman_jazzy.sh
```

Open a fresh terminal and load the course environment:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rdkdc_ws/install/setup.bash
ros2 pkg prefix rdkdc
```

Clone the authorized team repository using its actual URL (not supplied here) and check out `project`:

```bash
git clone <TEAM_REPOSITORY_URL>
cd UR5
git checkout project
cd FinalPush
matlab
```

If the repository is already cloned, use the appropriate existing path. Never overwrite a teammate's calibration or force-push a shared branch. Verify the actual branch and files before work.

**MATLAB Command Window:**

```matlab
clear ur; clear functions;
which ur_project -all
which ur5_interface -all
which executePushTask -all
which pushConfig -all
[files,products] = matlab.codetools.requiredFilesAndProducts('ur_project.m');
assert(all(startsWith(string(files),string(pwd)+"/")));
disp({products.Name}');
c = pushConfig();
assert(~c.calibrated);
P_IK = ur_project('IK','PLAN');
P_RR = ur_project('RR','PLAN');
assert(P_IK.ok && P_RR.ok);
```

Expected nominal result: candidate 8, 10 segments, 927 samples, no movement. All selected project functions should come from the new `FinalPush` directory. MATLAB's static dependency analysis is not a test of ROS connectivity or licenses.

## 7. Operating modes and RViz

| Mode | Example | Effect |
|---|---|---|
| PLAN | `P = ur_project('IK','PLAN');` | Offline planning only; no motion. |
| RVIZ | `ur_project('IK','RVIZ');` | Publishes preview joint states on `/finalpush_preview/joint_states`; requires a suitably configured visualization subscriber, not robot commands. |
| SIM | `resultIK = ur_project('IK','SIM');` | Executes using isolated mock hardware after environment and home checks. |
| TEACH | `T = ur_project('IK','TEACH');` | TA-supervised physical pendant handover and recording home/contact; leaves pendant control active. |
| ROBOT | `resultIK = ur_project('IK','ROBOT',T.qTeach);` | Physical execution; requires measured calibration, taught contact, environment verification and TA approval. |

For mock hardware only, with physical robot disconnected and ROS network isolated, launch in a separate Ubuntu terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rdkdc_ws/install/setup.bash
ros2 launch rdkdc ur5e_simulation.launch.py
```

The mock launch starts the course controller and RViz. Confirm the course node reports `use_fake_hardware: true`. Do not use the mock initialization procedure on a physical robot. SIM requires the robot already to be at the configured nominal home; use the previously validated mock-only initialization procedure from the lab manual if needed.

RViz scene setup (no robot motion):

```matlab
c = pushConfig();
P = ur_project('IK','PLAN');
visualizePushScene(c,P,0);
```

In RViz, set Fixed Frame to `base_link`, add a `MarkerArray` display with topic `/finalpush/scene`, and republish the scene. Load the saved `.rviz` configuration if available. Attached pen and holder markers follow `tool0`. The cube marker changes at the end of each push, not continuously. Wall and holder marker dimensions are illustrative; they are not collision geometry. The current marker cube is axis-aligned, so an oblique push direction requires a separate visual alignment review.

After confirming the isolated mock environment and reviewing the path, run either SIM method. Answer `SIM`, `GO` and `APPROVE` only after the corresponding checks. Save the output. The already validated simulation runs need not be repeated just to prepare the lab PC if the source is unchanged and offline checks pass.

## 8. Physical laboratory workflow — December 10

Follow the accompanying lab manual/checklist and the TA. This section is a workflow, not authorization to move the robot.

| Phase | Action and evidence required |
|---|---|
| 1. Station | Confirm assigned UR5e (not UR5), correct hardware launch and IP with TA, isolated ROS graph, working stop controls, cleared workspace. |
| 2. Read-only connection | Verify course node, unique joint-state source, six expected joint names, fresh feedback, controller mode and FK versus ROS TF. No motion commands. |
| 3. Calibration | Measure actual pen TCP offset/orientation, shaft radius, tip length, holder envelope, cube size, board height/bounds, wall and other obstacles. Verify base-frame alignment and real joint limits. |
| 4. Push direction | Establish the horizontal inward normal to the actual first cube face in `base_link`; verify sign with TA-supervised free-space teaching. |
| 5. Teach | Under TA control record a safe nonsingular home and initial shaft-contact configuration using TEACH. Save both. |
| 6. Offline plan | Update measured configuration and `qHome` in a station-specific working copy; keep calibration disabled. Plan using `T.qTeach` and inspect every segment. |
| 7. Physical review | Verify full arm/tool swept volume, cube/board/wall clearance, shaft contact, cable routing and controller limits with TA. Validate short free-space moves and tracking, then review a dry run. |
| 8. Experiment | Only after calibration and TA approval enable physical execution; use conservative profiles first. Verify first cube push, measure displacement, review replanned return and measure final residual. |
| 9. Repeat | Restore original cube location and approved home under TA supervision; run the second method if approved. Keep a separate calibration and result file for each experiment. |
| 10. Close | Save results, figures and calibration, stop/handover via course procedure and leave a safe workstation state. |

Physical launch command and robot IP are station-specific and **not verified in the available Lab 0**. Ask the TA rather than guessing or reusing the simulation launch. The code checks the course `use_fake_hardware` parameter is false for physical mode; that is not sufficient to establish correct hardware identity or safety.

### Configuration reference

| Field | Nominal simulation | Physical action |
|---|---|---|
| `c.gtc` | Translation `[.049;0;.12228]`, rotation identity | Measure signed offset and orientation in tool0 frame |
| `c.radius` | 0.010 m | Measure shaft diameter / 2 |
| `c.cubeWidth`, `c.cubeHeight` | 0.130 m each | Measure actual cube |
| `c.boardZ` | 0.005 m | Verify board surface in base coordinates |
| `c.boardMin`, `c.boardMax` | `[.15;.10]`, `[.55;.40]` m | Verify usable base-frame rectangular bounds |
| `c.tipLength`, `c.holderHeight` | 0.008 m, 0.046 m | Measure actual geometry; verify nominal holder model assumptions |
| `c.pushDirection` | `[1;0;0]` | Determine in base frame |
| `c.qHome` | Nominal simulated home | Replace with actual taught safe home |
| `c.distance` | 0.030 m | Task target |
| `c.liftClearance`, `c.minTipHeight` | 0.050 m, 0.010 m | Review full tool/arm clearance with TA |
| `c.sigmaMin` | 0.01 | Existing sampled singularity threshold |
| `c.maxSpeed`, `c.maxStep` | 0.10 rad/s, 0.035 rad | Retain unless TA validates alternative settings |
| `c.endpointTol` | 0.001 rad | Joint endpoint tolerance |
| `c.positionTol`, `c.rotationTol` | 0.0003 m, 0.001 rad | Cartesian endpoint tolerances |
| `c.cubeTol` | 0.002 m | Cube travel/residual tolerance |
| `c.physicalIKProfile`, `c.physicalRRProfile` | `CONSERVATIVE` | Default; other profiles unvalidated on hardware |
| `c.sceneEnabled` | true | Automatic scene updates are simulation-only |
| `c.calibrated` | false | Only set true after all required verification |

### How to determine the real push direction

Do not use screen-left/right or the tool's moving axes as a reference. Identify the desired inward normal to the cube face on the actual board, and use the base frame (RViz TF axes: X red, Y green, Z blue). With TA supervision, record two stationary free-space pen poses along that normal in the intended forward order, with the tool orientation unchanged. From the calibrated FK positions `pA` and `pB`, calculate:

```matlab
v = pB(:)-pA(:);              % both in base_link, metres
% Inspect v(3) and verify the taught direction is horizontal with TA.
assert(norm(v(1:2)) > 0);
u = [v(1:2);0];
u = u/norm(u);
disp(u);
```

Do not project away a substantial vertical error and proceed; re-teach the reference if it is not horizontal. Check that `u` points INTO the first face, is perpendicular to it, and that the path and displaced cube footprint stay in the workspace and away from obstacles. The sign reverses for the return push. Examples: `[1;0;0]` is +X, `[0;-1;0]` is -Y. For oblique directions validate the board/cube alignment and the visualization assumptions with the TA. The direction guide in the lab packet has diagrams.

### Teaching and planning commands

Only use TEACH with the assigned physical robot, correct launch and TA present:

```matlab
T = ur_project('IK','TEACH');
% Copy the verified T.qHome and measured geometry into pushConfig.m.
% Keep c.calibrated false for offline review.
P = ur_project('IK','PLAN',T.qTeach);
```

The program retains pendant control after teaching. The TA must return the robot to the verified home and restore ROS position control using the course procedure. Never automatically reset a physical robot to the simulation's nominal home. After all physical gates and supervised free-space validation have passed, the public ROBOT command is `ur_project('IK','ROBOT',T.qTeach)` or its RR counterpart. Do not set the calibration flag merely to bypass a failed check.

## 9. Results and interpretation

Latest mock-hardware regression results (December 9, 2026):

| Metric | IK | RR |
|---|---:|---:|
| Acceptance | 1 | 1 |
| Segments completed | 10/10 | 10/10 |
| Forward pen travel (mm) | 30.000000 | 29.980093 |
| Return pen travel (mm) | 30.000000 | 29.958706 |
| Inferred cube residual (mm) | 0.000000 | 0.021387 |
| Final joint home error (rad, reported) | 0 | 0 |
| Minimum recorded Jacobian singular value | 0.166069 | 0.166132 |
| RR correction iterations | 0 | 610 |
| Total experiment time (s, includes prompts) | 302.720 | 423.928 |

RR's maximum reported Cartesian endpoint error was 0.040712 mm (tool0 position). The simulated pen travel is computed from measured mock joint states and FK, not an independent physical sensor. The cube displacement/residual are inferred in SIM; do not report them as measured real-world manipulation. Execution time comparison is specific to the two implementations and includes different command strategies. These are individual regression runs, not statistical performance estimates.

### Result structure and logging

`P` (planning output) includes `ok`, `points`, `Q`, `tip`, `segments`, `qTeach`, `qHome` and `u`. Each segment contains `name`, `kind`, `Q` (joint waypoints) and `G` (desired tool poses).

Execution returns a `result` structure and saves a uniquely named `*_push.mat` file. Successful runs contain:

- `method`, `isSimulation`, `config`, `ok`, `completedSegments`, `totalTime`.
- `nominal`, `returnPlan`, `segments` (with recorded joint history, endpoint errors, execution time and sampled singular value).
- `p1Measured`, `p2Measured`, `p3Measured`, `p4Measured` and `penForward`, `penReturn`.
- `penForwardNominalReference`, `penReturnNominalReference` for comparison with older metrics.
- `cubeForward`, `cubeResidual`, `cubePhysicallyMeasured`, `homeError`, `minimumSigma`, `totalIterations`.

Travel is calculated from both measured contact-pose endpoints: `u'*(p2-p1)` and `-u'*(p4-p3)`. Cube residual is independently measured on hardware, inferred from these distances in simulation. The code also checks nominal endpoint consistency in the return planner. On errors, inspect the partial saved file; an interrupted MATLAB process is not guaranteed to reach its error handler.

To save completed results explicitly (use variable names from your actual run):

```matlab
save('IK_Simulation_Validated_Final.mat','resultIK_Final');
save('RR_Simulation_Validated_Final.mat','resultRR_Final');
save('Final_Validated_Comparison.mat','resultIK_Final','resultRR_Final');
```

For hardware runs use distinct names, record calibration, starting cube mark, actual forward displacement, final residual, observed alignment, controller profile and any stops. Avoid overwriting the simulation baseline.

## 10. Troubleshooting and limitations

| Symptom | Response |
|---|---|
| `ur_project` not found or shadowed | Set MATLAB current directory to the team `FinalPush` and check `which ... -all`. |
| ROS node unavailable | Check course environment sourcing, actual launch, ROS graph and station assignment with TA. |
| Wrong fake-hardware parameter | Stop; verify intended launch and robot identity. Never bypass the mode check. |
| Home mismatch | Do not run task; verify actual taught home and restore under TA control. |
| Near singularity / no IK | Reassess taught pose, geometry and limits offline; do not lower threshold to force a solution. |
| RR convergence / tracking failure | Stop, save logs, inspect actual configuration and controller behavior; do not automatically retry on hardware. |
| Cube tips, rotates, loses contact or hits holder | Stop via course-approved method; inspect and re-teach/replan with TA. |
| RViz marker absent | Check Fixed Frame, MarkerArray topic and republish. Marker failure is not evidence that motion failed. |
| Lost/stale joint feedback | Stop and verify joint-state source and freshness with TA; do not rely on the feedback reader alone. |

**Known limitations:** sampled joint, Jacobian, tip-height and corridor checks do not cover full swept-volume collision geometry or guarantee actual interpolation/acceleration limits. The unchanged professor interface can block awaiting joint feedback and may silently leave zero entries for missing names; the executor's numerical checks cannot independently detect all malformed messages. It is not a certified safety system. `Ctrl+C`, an exception, or a failed software assertion may not cancel an already published trajectory. Use the TA-approved physical stop procedure. Actual TCP, workspace dimensions, physical tracking and alternative execution profiles remain unvalidated as of this baseline.

## 11. Team working agreement

- Keep `project` branch as the portable validated baseline; use a separate working copy or branch for station calibration and experimental changes.
- Do not edit the professor's interface or mathematical starter code. Keep each team member's calibration and results traceable.
- Before committing, review `git status` and `git diff --cached --stat`; commit only authorized project files. Never delete remote branches, rewrite history or force-push.
- Keep the validated ZIP checkpoint and lab packet accessible. Physical success is a separate milestone from simulation success.

### Sources and documentation

- EN.530.646 Lab 0 Instructions (Fall 2026, pp. 1–4): Wyman setup script, MATLAB toolboxes and mock simulation launch.
- Project source audit and final installer (December 9): configuration, planner, interface and execution profiles.
- Final IK/RR mock-hardware logs and team-repository dependency/offline verification (December 9).
- Companion lab packet: laboratory manual, printable checklist, visual calibration guide, visual push-direction guide and troubleshooting cheat sheet.

This README summarizes the tested project and its documented workflow. It is not a replacement for the course's hardware procedures or the TA's approval.
