% 2.4
function T_final = ForwardKinematics(M, B_list, thetalist)
    % Write this fυnction
    num_joints = length(thetalist);
    T_final = eye(4);

    for i = 1:num_joints
        Bi = B_list(:, i);
        theta = thetalist(i);
        T_joint = twist2T(Bi, theta);
        T_final = T_final * T_joint;
    end
    T_final = T_final * M;
end