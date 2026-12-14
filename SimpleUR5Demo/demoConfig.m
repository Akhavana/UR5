function [c,qTeach] = demoConfig()
% Keep the measured geometry and limits from the current lab configuration.
c = pushConfig();
c.qHome = [1.30889809131622;-1.949022909204;2.55794221559633; ...
           -2.29418387035512;-1.56250268617739;-0.196968857442037];
c.pushDirection = [0;1;0];  % intended +Y push in robot base frame
c.distance = 0.030;
c.physicalIKProfile = 'BOUNDED_TIMED';
c.physicalRRProfile = 'CONSERVATIVE';
assert(isfile('DemoContact.mat'),'Capture the new contact first: save(''DemoContact.mat'',''qTeach'')');
s = load('DemoContact.mat','qTeach');
qTeach = s.qTeach(:);
end
