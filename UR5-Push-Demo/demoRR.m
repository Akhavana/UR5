function result = demoRR(mode)
% demoRR('PLAN') previews; demoRR('ROBOT') executes under TA supervision.
if nargin==0, mode='PLAN'; end
result = demoRun('RR',mode);
end
