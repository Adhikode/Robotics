function Tinv = invertT(T)
    R = getRFromT(T);
    p = getPFromT(T);

    Tinv = [R', -(R'*p); 0,0,0,1];
end