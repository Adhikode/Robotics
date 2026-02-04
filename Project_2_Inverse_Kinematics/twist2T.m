function T = twist2T(S, theta)
    % Special Case if Zero
    if(norm(S(1:3))==0)
        T = [1,0,0,S(4)*theta;0,1,0,S(5)*theta;0,0,1,S(6)*theta;0,0,0,1];
    else
        % Otherwise apply rodrigues stuff, basically taken directly from
        % the book
        R = rodrigues(S(1:3),theta);
        w = S(1:3);
        w_skew = makeVectorSkew(w);
        p = (eye(3)*theta + (1-cos(theta))*w_skew + (theta-sin(theta))*w_skew*w_skew)*S(4:6);
        T = [R,p;0,0,0,1];
    end
    
end