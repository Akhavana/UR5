function mu = manipulability(J, measure)

switch lower(measure)

    case 'sigmamin'

        s = svd(J);
        mu = min(s);

    case 'detjac'

        mu = abs(det(J));

    case 'invcond'

        s = svd(J);

        if max(s) == 0
            mu = 0;
        else
            mu = min(s)/max(s);
        end

    otherwise

        error('Invalid manipulability measure.');

end

end