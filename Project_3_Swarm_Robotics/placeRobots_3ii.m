function robot_array = placeRobots_3ii(robot_parameters)
    % Configuration 3ii: All robots placed north
    robot_array = [];

    id_index = 3;  % Start the robot ID from 3
    
    % Create a grid of robots with random orientations
    for xx = ([0:3:21] - 15) 
        for yy = ([0:3:21] - 15)  
            noise_vector = 0.02 * [rand, rand]; 
            
            robot_array = [robot_array, robot([xx, yy] + noise_vector, 0, robot_parameters.role_flocking, id_index)];
            
            
            robot_array(end).orientation = pi/2; 
            
            
            % robot_array(end).logic.orientation = random_orientation;
            
            % Increment the robot ID
            id_index = id_index + 1;
        end
    end
end
