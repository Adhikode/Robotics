function AdT = makeAdjoint(T)
    R = getRFromT(T);
    p = getPFromT(T);
    skew_p = makeVectorSkew(p);
    AdT = [R, zeros(3, 3); skew_p*R, R];
end

