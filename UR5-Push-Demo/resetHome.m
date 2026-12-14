function resetHome()
% Restore original home without commanding movement.
c=pushConfig();
qHome=defaultHome();
disp('Original home (degrees):'); disp(rad2deg(qHome));
assert(strcmp(input('Restore original home? Type SAVE: ','s'),'SAVE'),'Cancelled.');
saveCalibration(fullfile(c.root,'HomeConfig.mat'),struct('qHome',qHome));
disp('Original home restored. No movement commanded.');
end
