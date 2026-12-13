function Tinv = FINV(T)
R = T(1:3,1:3);
p = T(1:3,4);

Rinv = R';
pinv = -R' * p;

Tinv = [Rinv, pinv;
    0 0 0 1];

end