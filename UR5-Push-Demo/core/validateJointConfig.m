function validateJointConfig(q,c)
q=q(:);
assert(numel(q)==6 && isreal(q) && all(isfinite(q)), 'Invalid joint measurement.');
assert(all(q>=c.limits(:,1) & q<=c.limits(:,2)), 'Joint limits exceeded.');
assert(min(svd(urBodyJacobian(q,c.robotType)))>=c.sigmaMin, 'Near singularity.');
end
