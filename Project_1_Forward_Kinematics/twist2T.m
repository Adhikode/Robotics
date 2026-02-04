function T = twist2T(S, theta)
    % Ѕреϲіаl Ϲаѕе іf Ζего
    if(norm(S(1:3))==0)
        T = [1,0,0,S(4)*theta;0,1,0,S(5)*theta;0,0,1,S(6)*theta;0,0,0,1];
    else
        w = S(1:3);
        sk_w = makeVectorSkew(w);
        v = S(4:6);
        R = rodrigues(w, theta);
        p = (eye(3)*theta + (1 - cos(theta))*sk_w + ((theta - sin(theta)) * sk_w * sk_w)) * v;
        T = [R, p; 0, 0, 0, 1];
    end
    
end