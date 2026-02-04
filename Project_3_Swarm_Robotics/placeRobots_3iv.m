function robot_array = placeRobots_3_iv(robot_parameters)
    % Configuration: Robots placed in a circle
    robot_array = [];

    id_index = 3;
    num_robots = 50;  
    radius = 15;  

    angle_increment = 2 * pi / num_robots;

    for i = 1:num_robots
        theta = i * angle_increment;
        xx = radius * cos(theta);
        yy = radius * sin(theta);

        noise_vector = 0.1 * [rand, rand];

        robot_array = [robot_array, robot([xx, yy] + noise_vector, 0, robot_parameters.role_flocking, id_index)];
        id_index = id_index + 1;

        robot_array(end).orientation = theta;  
end

