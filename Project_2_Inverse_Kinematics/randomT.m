function T = randomT()
    x_vec = [2*rand-1;2*rand-1;2*rand-1];
    x_vec = x_vec/norm(x_vec);

    temp_y = [2*rand-1;2*rand-1;2*rand-1];
    temp_y = temp_y /norm(temp_y);

    z_vec = cross(x_vec, temp_y);
    z_vec = z_vec / norm(z_vec);
    y_vec = cross(z_vec,x_vec);

    R = [x_vec, y_vec, z_vec];
    p = [rand-0.5, rand-0.5, rand-0.5]'*20;

    T = [R,p;0,0,0,1];

end