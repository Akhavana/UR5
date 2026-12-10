function gstPath = createCartesianPath( ...
    pStart, pEnd, R, gtc, N)

s = linspace(0,1,N);

gstPath = zeros(4,4,N);

for i = 1:N

    % Straight-line Cartesian position
    p = pStart + s(i)*(pEnd - pStart);

    % Contact frame pose
    gsc = [R, p;
        0 0 0 1];

    % Convert contact pose to tool0 pose
    gstPath(:,:,i) = gsc*FINV(gtc);

end

end