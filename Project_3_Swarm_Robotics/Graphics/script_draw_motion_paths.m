hold on
for(ii = 1:length(robot_array))
    xys = robot_array(ii).position_history;
    plot(xys(:,1),xys(:,2));
end