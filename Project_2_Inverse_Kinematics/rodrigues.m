function R = rodrigues(w, theta)
    % This function takes in 3x1 vector w and the angle of rotation theta
    % and outputs the associated rotation matrix
    sk_w = makeVectorSkew(w);

    R = eye(3) + sin(theta)*sk_w + (1-cos(theta))*sk_w*sk_w;
end