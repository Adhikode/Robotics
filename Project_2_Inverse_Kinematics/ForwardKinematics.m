function T_final = ForwardKinematics(M, Blist, thetalist)
    % Start with the T_final being the same as the start configuration
    T_final = M;
    
    % Go through each joint and shift the location of the joint
    for ii = 1:length(thetalist)
        body_screw = Blist(:,ii);
        T_final = T_final*twist2T(body_screw, thetalist(ii));
    end
end