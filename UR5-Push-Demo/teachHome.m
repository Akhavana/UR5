function teachHome()
% Optional: save a stationary TA-approved home. No motion.
c=pushConfig();
assert(strcmp(input('TA confirms stationary robot at safe new home? Type YES: ','s'),'YES'),'Cancelled.');
qHome=captureJoints(c);
g=urFwdKin(qHome,c.robotType)*c.gtc;
assert(g(3,4)>c.boardZ+c.minTipHeight,'Home pen height too low.');
disp('New home (degrees):'); disp(rad2deg(qHome));
assert(strcmp(input('Save new home? Type SAVE: ','s'),'SAVE'),'Not saved.');
saveCalibration(fullfile(c.root,'HomeConfig.mat'),struct('qHome',qHome));
disp('Home saved. Rerun both PLAN commands before any demo.');
end
