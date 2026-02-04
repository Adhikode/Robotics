function drawRobot(M0E, M05, M04, M03, M02, M01, B_list, theta_list)
    % Draw ϹЅҮЅ at end effector
    T_end = ForwardKinematics(M0E, B_list, theta_list);
    drawCsys3D(T_end ,0.25);
    
    % Parameters
    L1 = 0.089;
    L2 = 0.425;
    L3 = 0.392;
    L4 = 0.095;
    L5 = 0.082;
    L6 = 0.020;

    % These just set how big it is. Bigger numbers = fatter robot
    l = 0.05;
    w = 0.05;
    
    % Calculate the locations of the transfоrmation matrices associated
    % with each joint
    T_j1 = T_end * invertT(ForwardKinematics(invertT(M01) * M0E, B_list(:,2:6), theta_list(2:6)));
    T_j2 = T_end * invertT(ForwardKinematics(invertT(M02) * M0E, B_list(:,3:6), theta_list(3:6)));
    T_j3 = T_end * invertT(ForwardKinematics(invertT(M03) * M0E, B_list(:,4:6), theta_list(4:6)));
    T_j4 = T_end * invertT(ForwardKinematics(invertT(M04) * M0E, B_list(:,5:6), theta_list(5:6)));
    T_j5 = T_end * invertT(ForwardKinematics(invertT(M05) * M0E, B_list(:,6), theta_list(6)));
   
    
    % Draw the robot links for each joint
    drawRobotLink_yzCoincident(T_end,   -L6,l,w,[1,1,1]);
    drawRobotLink_yzCoincident(T_j5,    -L5,l,w,[1,0,0]);
    drawRobotLink_xyCoincident(T_j4,    l,w,-L4,[0,1,0]);
    drawRobotLink_xyCoincident(T_j3,    l,w,-L3,[0,0,1]);
    drawRobotLink_xyCoincident(T_j2,    l,w,-L2,[1,1,0]);
    drawRobotLink_xyCoincident(T_j1,    l,w,-L1,[1,0,1]);
end

