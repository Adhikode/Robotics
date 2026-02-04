function T = randT()
    vx = rand(3,1);
    vx = vx/norm(vx);
    vtemp = rand(3,1);
    vtemp = vtemp/norm(vtemp);
    vy = cross(vx, vtemp);
    vy = vy/norm(vy);
    vz = cross(vx, vy);


    R = [vx, vy, vz];

    p = 5*(rand(3,1)-.5);

    T = [R, p; 0, 0, 0, 1];

end





