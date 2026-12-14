function [c,qTeach] = demoConfig()
% One source of truth for geometry, home and execution profiles.
c = pushConfig();
file = fullfile(c.root,'DemoContact.mat');
assert(isfile(file),'No local contact. Run teachContact first.');
s = load(file,'qTeach');
assert(isfield(s,'qTeach'),'Invalid DemoContact.mat. Run teachContact again.');
qTeach = s.qTeach(:);
validateJointConfig(qTeach,c);
validateJointConfig(c.qHome,c);
% A contact is present; each physical run still requires TA verification.
c.calibrated = true;
end
