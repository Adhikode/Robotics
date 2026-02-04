function Ad_T = getAdjointT(T)
    % Returns the adjoint of some Transformation matrix T
    R = getRFromT(T);
    p = getPFromT(T);
    
    % Assemble the quadrants
    ul = R;
    ur = zeros(3);
    bl = makeVectorSkew(p)*R;
    br = R;

    % Assemble Adjoint
    Ad_T = [ul, ur;...
            bl, br];
end