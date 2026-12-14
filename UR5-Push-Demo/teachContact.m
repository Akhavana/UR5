function teachContact()
% Teach the near-side pen contact with the robot stopped. No motion.
c=pushConfig();
assert(strcmp(input('TA confirms stationary robot, vertical pen and near-face contact? Type YES: ','s'),'YES'),'Cancelled.');
qTeach=captureJoints(c);
g=urFwdKin(qTeach,c.robotType)*c.gtc;
disp('Captured joints (degrees):'); disp(rad2deg(qTeach));
disp('Captured pen center (mm):'); disp(1000*g(1:3,4));
% Check all ten nominal segments BEFORE saving.
P=planPushTask(c,qTeach);
assert(P.ok,'Contact plan rejected. Reposition and retry.');
disp('Nominal P1 P2 P3 P4 (mm):'); disp(1000*P.points);
assert(strcmp(input('TA confirms measured geometry and contact; save? Type SAVE: ','s'),'SAVE'),'Not saved.');
saveCalibration(fullfile(c.root,'DemoContact.mat'),struct('qTeach',qTeach));
disp('Contact saved. Clear the pen safely, return home, then run both PLAN commands.');
end
