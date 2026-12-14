function J = urBodyJacobian(q, type)

    switch type
        case 'ur5'
            L = [0.089159, 0.425, 0.39225, ...
                 0.10915, 0.09465, 0.0823];
        case 'ur5e'
            L = [0.1625, 0.425, 0.3922, ...
                 0.1333, 0.0997, 0.0996];
        otherwise
            error('Invalid robot type.');
    end

    L0 = L(1);
    L1 = L(2);
    L2 = L(3);
    L3 = L(4);
    L4 = L(5);

    % Joint axes
    w = [0  0  0  0  0  0;
         0  1  1  1  0  1;
         1  0  0  0 -1  0];

    % Points on joint axes
    r = [0  0   L1  L1+L2  L1+L2  L1+L2;
         0  0   0   0      L3     L3;
         0  L0  L0  L0     L0     L0-L4];

    % Spatial Jacobian
    Js = zeros(6,6);
    g = eye(4);

    for i = 1:6
        v = -cross(w(:,i), r(:,i));
        xi = [w(:,i); v];
        Js(:,i) = Adjoint(g)*xi;
        xi_hat = [skew(w(:,i)), v;
                  0 0 0 0];
        g = g*expm(xi_hat*q(i));

    end

    %Forward kinematics
    gst = urFwdKin(q, type);

    %spatial Jacobian to body Jacobian
    J = Adjoint(FINV(gst))*Js;

end


%Adjoint
function A = Adjoint(g)

    R = g(1:3,1:3);

    p = g(1:3,4);

    A = [R,           zeros(3);
         skew(p)*R,   R];

end


%Skew-symmetric matrix
function S = skew(w)

    S = [0      -w(3)   w(2);
         w(3)    0     -w(1);
        -w(2)    w(1)   0];

end