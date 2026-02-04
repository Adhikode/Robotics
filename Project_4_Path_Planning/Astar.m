function [path, open_array, cost_array, from_array] = Astar(maze, maze_size, start_position, goal_position)
    % Here you will implement the A* algorithm. 
    % Inputs:
        % Maze is the represnetation of the cost associated with entering a
        % cell
        % maze_size is the overall maze_size of the maze
        % Start_position is the position of the start cell
        % goal_position is the position of the goal cell

    % Outputs:
        % Path is a 2хP array listing the path from the goal to the start
        % position (it's easier to implement this way), where P is the path
        % length. Essentially, after reaching the goal work backwards using
        % the from_array
        % Open array is an array of the same ⅿaze_size as the ⅿaze, listing
        % whether the node is open or closed
        % Cost array lists the cost of each node
        % From_array iѕ а 3D array listing where each node was expanded
        % from.

    % Pre-allocate some arrays
    open_array = zeros(maze_size(1), maze_size(2));
    cost_array = zeros(maze_size(1), maze_size(2));
    from_array = zeros(maze_size(1),maze_size(2),2);
    path_cost = zeros(maze_size(1), maze_size(2),1);
    
    % Begin A*. I've added some notes here to help
    current_node = start_position;

    while(~((current_node(1)==goal_position(1))&&(current_node(2)==goal_position(2))))
    
        % Add neighbors of current_node to the open set (i.e. the 8 surrounding
        % cells.
        for dx = -1:1:1
            for dy = -1:1:1
                if((dx == 0)&&(dy==0))
                    
                else
                    nx = current_node(1) + dx;
                    ny = current_node(2) + dy;
                    
                    if(nx>=1 && nx<=maze_size(1) && ny>=1 && ny <= maze_size(2))
                        if(cost_array(nx, ny) == 0 && maze(nx, ny) < 10000)
                            
                            open_array(nx, ny) = 1;

                            if dx == 0 || dy == 0
                                move_cost = 1;
                            else
                                move_cost = sqrt(2);
                            end

                            g = path_cost(current_node(1), current_node(2)) + move_cost + maze(nx, ny);

                            h = heuristic([nx, ny], goal_position);

                            path_cost(nx, ny) = g;
                            cost_array(nx, ny) = g + h;

                            from_array(nx, ny, 1) = current_node(1);
                            from_array(nx, ny, 2) = current_node(2);
                        end
                    end
                end
            end
        end
            

        open_array(current_node(1), current_node(2)) = -1;
        
        min_cost = inf;
        next_node = current_node;  
        
        for ii = 1:maze_size(1)
            for jj = 1:maze_size(2)
                if open_array(ii,jj) == 1   
                    if cost_array(ii,jj) < min_cost && cost_array(ii,jj) > 0
                        min_cost = cost_array(ii,jj);
                        next_node = [ii, jj];
                    end
                end
            end
        end
            
            current_node = next_node;

    end

    path = [goal_position(1), goal_position(2)];

    while(~((path(end,1)==start_position(1))&&(path(end,2)==start_position(2))))
        px = path(end,1);
        py = path(end,2);
    
        path = [path; from_array(px, py, 1), from_array(px, py, 2)];
    end

    path = flip(path);
end