function communication_handler(robot_array, max_comm_dist)
    n_robots = length(robot_array);
    for(ii = 1:n_robots)
        robot_array(ii).clearCommIn();
    end
    
    % Local Messages ------------------------------------------------------
%     localmsg = [robot_array.comm_out];
    % Take Every robot and compare it to the other robots
    for(r1 = 1:(n_robots-1))
        m1 = robot_array(r1).comm_out;
        for(r2 = (r1+1):n_robots)
            % Get the vector of communication
            comm_vector = (robot_array(r2).position - robot_array(r1).position);

            % Only complete the transmission if within some distance
            distance = norm(comm_vector);
            if(distance<max_comm_dist)
%                 distance
                comm_vector_in = comm_vector./distance;
% % % % %                 distance
% % % % %                 r1
% % % % %                 r2
%                 angle_comm = atan2(comm_vector(2),comm_vector(1) );
                % Communication format: [distance, heading, message
                % (whatever length might be used)
                r1f = [cos(robot_array(r1).orientation), sin(robot_array(r1).orientation)];
                r2f= [cos(robot_array(r2).orientation), sin(robot_array(r2).orientation)];

                r1s = [-sin(robot_array(r1).orientation), cos(robot_array(r1).orientation)];
                r2s = [-sin(robot_array(r2).orientation), cos(robot_array(r2).orientation)];

                r1c = -comm_vector_in;
                r2c = comm_vector_in;

                
            

                % x is forward
                r1comm_vector = -[dot(r1c,r1f); dot(r1c,r1s)];
                r2comm_vector = -[dot(r2c,r2f); dot(r2c,r2s)];
                r1comm_vector = r1comm_vector/norm(r1comm_vector);
                r2comm_vector = r2comm_vector/norm(r2comm_vector);
                
                m2 = robot_array(r2).comm_out;
                m2 = m2.addDistanceInfo(distance, r2comm_vector);
                robot_array(r1).loadCommIn(m2);
                
                m1 = m1.addDistanceInfo(distance, r1comm_vector);
                robot_array(r2).loadCommIn(m1);
            end
        end
    end

% %     % Global Messages -----------------------------------------------------
% %     no_global_role = robot_array(1).logic.param.role_general;
% %     for(r1 = 1:n_robots)
% %         if(robot_array(r1).logic.role ~= no_global_role)
% %             other_robots = [1:n_robots];
% %             other_robots(r1) = [];
% %             for(r2 = other_robots)
% %                 % Get the vector of communication
% %                 comm_vector = (robot_array(r2).position - robot_array(r1).position);
% %     
% %                 % Only complete the transmission if within some distance
% %                 distance = norm(comm_vector);
% %                 if(distance<max_comm_dist)
% %     %                 distance
% %                     comm_vector_in = comm_vector./distance;
% %     %                 angle_comm = atan2(comm_vector(2),comm_vector(1) );
% %                     % Communication format: [distance, heading, message
% %                     % (whatever length might be used)
% %                     broadcast = robot_array(r1).global_out;
% %                     broadcast.addDistanceInfo(distance, comm_vector_in);
% %                     robot_array(r1).loadGlobalIn(broadcast);
% %                 end
% %             end
% %         end
% %     end

end