function robot_array = placeRobots_1b(robot_parameters)
    % Here, we're going to build out robot_array one bit at a time. You
    % should probably do something like this if you're using a loop
    robot_array = [];

    % #Part1a
    robot_array = [robot_array,robot([0, 0], pi/2, robot_parameters.role_sun,0)];
    robot_array = [robot_array, robot([5, 0],pi/2,robot_parameters.role_planet, 1)];
end