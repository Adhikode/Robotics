% This script is going to draw all of the robots

% Loop through all the robots and have them draw themselves
for(ll = 1:length(robot_array))
    robot_array(ll).drawSelf();
end

% Set window bounds
daspect([1,1,1])
xlim(param.drawxlim);
ylim(param.drawylim);
grid on;


drawnow