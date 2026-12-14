function showConfig()
c=pushConfig();
disp('Home joints (degrees):'); disp(rad2deg(c.qHome));
fprintf('IK: %s | RR: %s | Push: %.1f mm\n',c.physicalIKProfile,c.physicalRRProfile,1000*c.distance);
fprintf('Cube width: %.1f mm | Pen diameter: %.1f mm\n',1000*c.cubeWidth,2000*c.radius);
file=fullfile(c.root,'DemoContact.mat');
if ~isfile(file)
    disp('Contact not taught. Run teachContact in the lab.'); return;
end
s=load(file,'qTeach'); q=s.qTeach(:);
validateJointConfig(q,c);
g=urFwdKin(q,c.robotType)*c.gtc;
disp('Contact joints (degrees):'); disp(rad2deg(q));
disp('Contact position (mm):'); disp(1000*g(1:3,4));
end
