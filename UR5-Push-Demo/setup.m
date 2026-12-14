function setup(mode,domain)
% setup: offline paths only. setup('ROBOT',6): connect without moving.
root = fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'core'),'-begin');
if nargin==0, mode='PLAN'; end
if nargin<2, domain=6; end
mode=upper(char(mode));
assert(ismember(mode,{'PLAN','ROBOT'}),'Use setup or setup(''ROBOT'',domain).');
if strcmp(mode,'PLAN')
    disp('Offline setup ready. Use showConfig or teachContact after robot setup.');
    return;
end
validateattributes(domain,{'numeric'},{'scalar','integer','nonnegative','<=',232});
domainText=num2str(domain);
if evalin('base','exist(''ur5e'',''var'')')
    assert(strcmp(getenv('ROS_DOMAIN_ID'),domainText), ...
        'Existing connection uses a different domain. Restart MATLAB before changing domains.');
else
    setenv('ROS_DOMAIN_ID',domainText);
    setenv('ROS_LOCALHOST_ONLY','1');
end
verifyPhysicalRobot();
if ~evalin('base','exist(''ur5e'',''var'')')
    ur5e=ur5_interface();
    pause(2);
    assignin('base','ur5e',ur5e);
end
disp('Robot interface ready. No motion commanded.');
disp('Use pendant for teaching; switch to ROS position control only with TA approval.');
end
