% Draw a circle with 3 cm radius from current pen position

q = ur.get_current_joints();
q = q(:);

% Get current pen position and orientation
g = urFwdKin(q,c.robotType)*c.gtc;
center = g(1:3,4);
R = g(1:3,1:3);

% Generate circle
theta = linspace(0,2*pi,100);

for i = 1:length(theta)

    p = center + [0.03*cos(theta(i));
                  0.03*sin(theta(i));
                  0];

    gTip = [R p; 0 0 0 1];
    gTool = gTip/c.gtc;

    Q = ur5InvKin(gTool,c.robotType);

    [~,k] = min(vecnorm(Q-q,2,1));
    q = Q(:,k);

    ur.move_joints(q,0.1);

end
