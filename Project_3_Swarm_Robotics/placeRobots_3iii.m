function robot_array = placeRobots_3iii(robot_parameters)
    % Configuration 3iii: Two symmetric groups, each with a 5x5 grid,
    % facing each other
    robot_array = [];

    id_index = 3;

    num_robots_per_group = 25;

    % Group 1: First 25 robots, facing south (-π/2 radians)
    count = 0;
    for(xx = ([0:3:12]-6)) 
        for(yy = ([0:3:12]+6)) 
            if count >= num_robots_per_group
                break; 
            end
            noise_vector = 0.01*[rand, rand]; 
            robot_array = [robot_array, robot([xx, yy] + noise_vector, 0, robot_parameters.role_flocking, id_index)];
            id_index = id_index + 1;
      
            robot_array(end).orientation = -pi/2;
            count = count + 1;
        end
        if count >= num_robots_per_group
            break;
        end
    end

    % Group 2: Next 25 robots, facing north (π/2 radians)
    count = 0;
    for(xx = ([0:3:12]-6))  
        for(yy = ([-6:-3:-18]))  
            if count >= num_robots_per_group
                break; 
            end
            noise_vector = 0.01*[rand, rand];  
            robot_array = [robot_array, robot([xx, yy] + noise_vector, 0, robot_parameters.role_flocking, id_index)];
            id_index = id_index + 1;
            robot_array(end).orientation =  pi/2;
            count = count + 1;
        end
        if count >= num_robots_per_group
            break;
        end
    end
end




