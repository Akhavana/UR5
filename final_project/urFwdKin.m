function gst = urFwdKin(q, type)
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
    L5 = L(6);

    % Joint axes
    w = [0  0  0  0  0  0;
         0  1  1  1  0  1;
         1  0  0  0 -1  0];

    % Points on joint axes
    r = [0  0   L1  L1+L2  L1+L2  L1+L2;
         0  0   0   0      L3     L3;
         0  L0  L0  L0     L0     L0-L4];

    % Zero configuration
    gst0 = [-1  0  0  L1+L2;
             0  0  1  L3+L5;
             0  1  0  L0-L4;
             0  0  0  1];

    % Product of exponentials
    gst = eye(4);
    for i = 1:6
        v = -cross(w(:,i), r(:,i));
        W = [0        -w(3,i)  w(2,i);
             w(3,i)   0       -w(1,i);
            -w(2,i)   w(1,i)   0];
        xi_hat = [W, v; 0 0 0 0];
        gst = gst*expm(xi_hat*q(i));
    end

    gst = gst*gst0;
end
