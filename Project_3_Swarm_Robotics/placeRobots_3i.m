function robot_array = placeRobots_3i(robot_parameters)
    % Here, we're going to build out robot_array one bit at a time. You
    % should probably do something like this if you're using a loop
    robot_array = [];

    id_index = 3;
    for(xx = ([0:3:21]-15))
        for(yy = ([0:3:21]-15))
            noise_vector = 0.01*[rand,rand];
            robot_array = [robot_array, robot([xx,yy]+noise_vector, 0, robot_parameters.role_flocking, id_index)];
            id_index = id_index + 1;
            robot_array(end).orientation = rand*pi*2;
            disp("____________");
            disp(robot_array);
        end
    end
end