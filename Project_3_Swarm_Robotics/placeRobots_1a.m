function robot_array = placeRobots_1a(robot_parameters)
    % Here, we're going to build out robot_array one bit at a time. You
    % should probably do something like this if you're using a loop
    robot_array = [];

    % #Part1a
    robot_array = [robot_array,robot([0, 0], 0, robot_parameters.role_part1a,0)];
end