function P = planPushTask(c,qTeach,qMeasured,p2Measured,returnDistance)
% First call plans nominal full path. Optional feedback call plans tail only.
qTeach=qTeach(:); u=c.pushDirection(:);
assert(numel(qTeach)==6 && all(isfinite(qTeach)) && isreal(qTeach));
assert(numel(u)==3 && abs(u(3))<1e-9 && abs(norm(u)-1)<1e-9);
assert(all(qTeach>=c.limits(:,1) & qTeach<=c.limits(:,2)));
T=urFwdKin(qTeach,c.robotType)*c.gtc;
R=T(1:3,1:3); p1=T(1:3,4);
assert(norm(R(:,3)-[0;0;-1])<2*sin(deg2rad(2)/2),'Teach pen within 2 degrees of downward.');
% Preserve taught tip position and yaw, project orientation to exactly vertical.
x=R(:,1); x(3)=0; x=x/norm(x); z=[0;0;-1]; R=[x,cross(z,x),z];
qAligned=nearestIK([R,p1;0 0 0 1]*FINV(c.gtc),qTeach,c);
assert(norm(qAligned-qTeach,inf)<0.1,'Alignment too far from taught pose.');
assert(p1(3)>c.boardZ+c.minTipHeight,'Tip too low.');
assert(p1(3)+c.gtc(3,4)-c.holderHeight > c.boardZ+c.cubeHeight+c.minHolderClearance,'Nominal holder vertical clearance insufficient.');
assert(p1(3)+c.tipLength < c.boardZ+c.cubeHeight,'Shaft does not overlap cube (nominal tip length).');
R2=rz(pi)*R;

if nargin<3
    p2=p1+c.distance*u; back=c.distance;
else
    p2=p2Measured(:); back=returnDistance;
    assert(abs(back-c.distance)<=c.cubeTol,'Unexpected cube travel. Stop and inspect.');
    D=p2-p1;
    assert(norm(D-u*(u'*D))<=c.positionTol,'First endpoint moved off line.');
    assert(abs(u'*D-back)<=c.cubeTol,'Measured pen and cube travel disagree.');
end
p3=p2+(c.cubeWidth+2*c.radius)*u; p4=p3-back*u;
v=cross([0;0;1],u);
for p=[p1,p2]
    center=p+(c.cubeWidth/2+c.radius)*u;
    corners=center+c.cubeWidth/2*[u+v,u-v,-u+v,-u-v];
    assert(all(corners(1:2,:)>=c.boardMin,'all') && all(corners(1:2,:)<=c.boardMax,'all'),'Cube footprint outside calibrated board.');
end
zHigh=max([p1(3),p2(3),c.boardZ+c.cubeHeight+c.liftClearance]);
hi=@(p) [p(1:2);zHigh];
P.points=[p1,p2,p3,p4]; P.u=u; P.qTeach=qTeach; P.qHome=c.qHome(:);
P.segments=struct('name',{},'kind',{},'Q',{},'G',{});
if nargin<3
    % Solve lift backwards from the taught configuration to preserve its branch.
    A=cart(p1,hi(p1),R,c); V=verifyPath(A,qAligned,c.limits);
    assert(V.ok,'Cannot lift from taught configuration: %s',V.reason);
    P.segments(end+1)=joint('Home to elevated start',c.qHome,V.q(:,end),c);
    P.segments(end+1)=pack('Lower to first contact','Cartesian',fliplr(V.q),A(:,:,end:-1:1));
    P.segments(end+1)=solve('First push',cart(p1,p2,R,c),qAligned,c);
    q=P.segments(end).Q(:,end);
else
    q=qMeasured(:);
    % Use measured orientation as start; reject rather than silently snap.
    actual=urFwdKin(q,c.robotType)*c.gtc;
    assert(norm(actual(1:3,4)-p2)<1e-8);
    assert(norm(actual(1:3,1:3)-R,'fro')<0.003,'Measured orientation differs from taught pose.');
    R=actual(1:3,1:3); R2=rz(pi)*R;
end
P.segments(end+1)=solve('Lift after first push',cart(p2,hi(p2),R,c),q,c);
P.segments(end+1)=solve('Translate above cube',cart(hi(p2),hi(p3),R,c),P.segments(end).Q(:,end),c);
G=zeros(4,4,181);
for k=1:181
    a=pi*(k-1)/180;
    G(:,:,k)=[rz(a)*R,hi(p3);0 0 0 1]*FINV(c.gtc);
end
P.segments(end+1)=solve('Rotate holder above cube',G,P.segments(end).Q(:,end),c);
P.segments(end+1)=solve('Lower to opposite contact',cart(hi(p3),p3,R2,c),P.segments(end).Q(:,end),c);
P.segments(end+1)=solve('Return push',cart(p3,p4,R2,c),P.segments(end).Q(:,end),c);
P.segments(end+1)=solve('Final lift',cart(p4,hi(p4),R2,c),P.segments(end).Q(:,end),c);
P.segments(end+1)=joint('Return home',P.segments(end).Q(:,end),c.qHome,c);
P.Q=[]; P.tip=[];
for i=1:numel(P.segments)
    S=P.segments(i); Q=S.Q;
    assert(all(isfinite(Q),'all') && all(Q>=c.limits(:,1) & Q<=c.limits(:,2),'all'));
    assert(max(abs(diff(Q,1,2)),[],'all')<=0.100001,'Excess joint step.');
    if ~isempty(P.Q), assert(norm(P.Q(:,end)-Q(:,1),inf)<1e-6,'Segment discontinuity.'); end
    for k=1:size(Q,2)
        assert(min(svd(urBodyJacobian(Q(:,k),c.robotType)))>=c.sigmaMin,'Near singularity.');
        g=urFwdKin(Q(:,k),c.robotType)*c.gtc;
        assert(g(3,4)>c.boardZ+c.minTipHeight,'Tip too low along path.');
        P.tip(:,end+1)=g(1:3,4);
    end
    P.Q=[P.Q,Q];
end
P.ok=true;
end
function G=cart(a,b,R,c)
G=createCartesianPath(a,b,R,c.gtc,max(2,ceil(norm(b-a)/0.002)+1));
end
function S=solve(name,G,q,c)
assert(norm(urFwdKin(q,c.robotType)-G(:,:,1),'fro')<1e-4,'Start pose mismatch.');
V=verifyPath(G,q,c.limits); assert(V.ok,'%s: %s',name,V.reason);
S=pack(name,'Cartesian',V.q,G);
end
function S=joint(name,a,b,c)
V=planJointPath(a(:),b(:),c.limits); assert(V.ok,'%s: %s',name,V.reason);
S=pack(name,'Joint',V.q,V.G);
end
function S=pack(name,kind,Q,G)
S=struct('name',name,'kind',kind,'Q',Q,'G',G);
end

function R=rz(a)
R=[cos(a),-sin(a),0;sin(a),cos(a),0;0,0,1];
end

function q=nearestIK(g,q0,c)
A=ur5InvKin(g,c.robotType); best=inf; q=[];
for k=1:size(A,2)
    a=A(:,k); if ~isreal(a)||any(~isfinite(a)), continue; end
    a=a+2*pi*round((q0-a)/(2*pi));
    if any(a<c.limits(:,1)|a>c.limits(:,2)), continue; end
    if norm(urFwdKin(a,c.robotType)-g,'fro')>1e-6, continue; end
    if min(svd(urBodyJacobian(a,c.robotType)))<c.sigmaMin, continue; end
    d=norm(a-q0); if d<best, best=d; q=a; end
end
assert(~isempty(q),'No feasible aligned IK solution.');
end
