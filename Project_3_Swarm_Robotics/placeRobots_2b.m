function robot_array = placeRobots_2(robot_parameters)
    % Here, we're going to build out robot_array one bit at a time. You
    % should probably do something like this if you're using a loop
    robot_array = [];

    % #Part2
    % For now, we are just going to hard-code most of these
    % Robot initialization: robot( [position x, position y], role, id)

    % Create the seed robots --------------------------------------------
    seed_location_1 = [-15, -15];
    % seed_location_2 = [10, -15]; % change
    % seed_location_3 = [-15, 10]; % change

    robot_array = [robot_array, robot(seed_location_1, 0, robot_parameters.role_seed_1, 1)];
    % robot_array = [robot_array, robot(seed_location_2, 0, robot_parameters.role_seed_2, 2)];
    % robot_array = [robot_array, robot(seed_location_3, 0, robot_parameters.role_seed_3, 3)];
    
    % Create the rest
    xs = [0:5:25]-15;
    ys = [0:5*cos(pi/6):25]-15;
    id_index = 3;
    for(xx = 1:6)
        for(yy = 1:6)
            yp = ys(yy);

            if(mod(yy,2))
                xp = xs(xx);
            else
                xp = xs(xx)+2.5;
            end
            % Check if at seed locations
            check_condition = any( [all([xp,yp]==seed_location_1)]);%, ...
                                    %all([xp,yp]==seed_location_2),...
                                    %all([xp,yp]==seed_location_3)]);
            if(check_condition)
                % Do nothing because we are at a seed location
            else
                robot_array = [robot_array, robot([xp,yp], 0, robot_parameters.role_general, id_index)];
                id_index = id_index + 1;
            end
        end
    end
end