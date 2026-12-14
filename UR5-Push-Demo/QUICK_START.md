# Demo-day commands

```matlab
setup('ROBOT',6)  
showConfig
```

1. Use pendant to teach vertical near-face contact, robot stopped: `teachContact` (YES, SAVE).
2. Clears pen from cube and confirms recovery path. Restore ROS position control:

```matlab
ur5e.switch_to_ros_control(); pause(2);
ur5e.activate_pos_control(); pause(2);
returnHome

demoIK('PLAN');
demoRR('PLAN');
```

3. With TA approval, run `resultIK = demoIK('ROBOT');`. Record actual cube displacement in mm. Verify home, reset cube safely, run `resultRR = demoRR('ROBOT');`.
4. New contact? Repeat `teachContact` and steps 2–3. New home? `teachHome` (YES, SAVE). Original home? `resetHome` (SAVE). Replan after changes.

Never clear ur5e between runs. Do not restart after an interrupted motion without TA recovery. No automatic motion from calibration commands. Full instructions: README.md.
