% Draws a 3 cm radius circle from current pen position

q = ur.get_current_joints();
q = q(:);

% Current pen pose
g = urFwdKin(q, c.robotType) * c.gtc;
center = g(1:3, 4);
R = g(1:3, 1:3);
invGtc = inv(c.gtc);

% Circle points
nPts = 100;
theta = linspace(0, 2*pi, nPts);
radius = 0.03;
P = center + [radius * cos(theta);
              radius * sin(theta);
              zeros(1, nPts)];

Qpath = zeros(6, nPts);
gTip = eye(4);
gTip(1:3, 1:3) = R;

% Joint positions
for i = 1:nPts
    gTip(1:3, 4) = P(:, i);
    gTool = gTip * invGtc;

    Q = ur5InvKin(gTool, c.robotType);

    % Find closest joint config using distance
    d2 = sum((Q - q).^2, 1);
    [~, k] = min(d2);
    q = Q(:, k);

    Qpath(:, i) = q;
end

ur.move_joints(Qpath, 5.0);
