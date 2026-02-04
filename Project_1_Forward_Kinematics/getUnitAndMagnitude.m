function [u, mag] = getUnitAndMagnitude(v)
    u = v/norm(v);
    mag = norm(v);
end