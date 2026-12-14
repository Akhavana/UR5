function result = demoIK(mode)
% demoIK('PLAN') previews; demoIK('ROBOT') executes under TA supervision.
if nargin==0, mode='PLAN'; end
result = demoRun('IK',mode);
end
