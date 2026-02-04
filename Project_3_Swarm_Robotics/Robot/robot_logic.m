classdef robot_logic < handle
    % This is the main class you will be modifying to change the behavior
    % of the robot
    
    properties
        % Properties
        id = 0;
        role = 0;
        param = [];
        
        showtext = true;
        text = 'hi'

        tick = 0;

        % Output Values
        out_color = [0,0,0];
        % movement_vector = [0, 0];
        out_move_forward = 0;
        out_move_spin = 0;

        % Measured Values
        in_light_heading;
        in_compass;
        
        % Communication Values
        comm_in = [];
        comm_out = [];
        previous_comm_out = [];

        global_in = [];
        global_out = [];

        new_comm_recieved = false;
        new_global_recieved = false;

        hop_counts = [];
        hop_origins = [];
        

        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Logic values
        position_estimate = [0, 0];

        orientation = 0;
        
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    end
    
    methods
        % Initialization
        function self = robot_logic(role, id)
            self.role = role;
            self.param = robot_parameters();
            self.id = id;

            % Seeds
            if(300 > self.role > 200)
                self.out_color = [1, 0, 0];
                self.showtext = true;
                self.text = sprintf("seed %d", self.role);
                self.global_out = broadcast_global(self.id, [], 1);
            end
            % General
            if(self.role == self.param.role_general)
                self.out_color = [0, 0, 1];
                self.showtext = 0;
            end
            self.comm_out = msg([],[],self.id);
            self.previous_comm_out = self.comm_out;
        end
        
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Primary Logic
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        function [fwd, spin] = runLogic(self, in_light_heading, in_compass, param)
            self.tick = self.tick+1;
            % Load sensor data
            self.in_light_heading = in_light_heading;
            self.in_compass = in_compass;

            % self.movement_vector = [0, 0];
            self.out_move_forward = 0;
            self.out_move_spin = 0;
            
            %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
            % Main logic
            % Logic for part 1a
            if(self.role == self.param.role_part1a)
                self.runLogicPart1a
            end

            % Logic for part 1b
            if(self.role == self.param.role_sun)
                self.comm_out = msg([],[],self.id);
                self.out_color = [1, 0.7, 0];
                self.text = "sun";
            elseif(self.role == self.param.role_planet)
                self.runLogicPlanet();
                self.out_color = [0, 0, 1];
                self.text = "planet";
            end

            % Logic for part 2
            if((self.role == self.param.role_general)||...
                    (self.role == self.param.role_seed_1)||...
                    (self.role == self.param.role_seed_2)||...
                    (self.role == self.param.role_seed_3))
                    
                [self.hop_origins, self.hop_counts] = self.hopCountPropagation();
                self.comm_out = msg(self.hop_origins, self.hop_counts, self.id);
                self.comm_out = self.comm_out.sortHopsByID();
    
                
                if(self.role==self.param.role_general)
                    self.runLogicGeneralHop();
                else
                    self.runLogicSeed();
                end
            end

            % Logic for part 3
            if(self.role == self.param.role_flocking)
                self.runLogicFlocking();
            end
            %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

            % Cleanup
            % out_move_xy = self.movement_vector;
            fwd = self.out_move_forward;
            spin = self.out_move_spin;
            self.clearCommIn();
        end
        
        % ---------------------------------------------------------
        % Main Logic Functions
        function runLogicPart1a(self)
            % Break into two distinct timeframes: before some threshold and
            % after. 
            threshold = 100;
            forward_speed = 1;
            spin_speed = 1;
            self.tick = self.tick + 1;
            if(self.tick <= threshold)
                self.out_move_forward = forward_speed;;
                self.out_move_spin = 0;
            else
                self.out_move_forward = forward_speed;
                self.out_move_spin = spin_speed;% Put Something Here else
            end
        end
        % ---------------------------------------------------------
        function runLogicPlanet(self)
            % Get the direction to and distance from the 'sun'
            [direction, distance] = self.getDirAndDist();

            if(~isempty(direction))
                % Should always be moving forward at some speed (self.out_move_forward)

                % Decide how to spin based on some rules (a good rule of
                % thumb would be to have max spin rate be around 4
            else
                % No action needed if outside of the communication range
            end
        end
        % ---------------------------------------------------------
        function runLogicSeed(self)R
            my_index = find(self.comm_out.hop_origins==self.id);
            if(my_index)
                self.comm_out.hop_counts(my_index) = 0;
            else
                self.comm_out.hop_origins   = [self.comm_out.hop_origins, self.id];
                self.comm_out.hop_counts    = [self.comm_out.hop_counts, 0];
            end

            self.text = sprintf("seed%d",self.role-200);
        end

        % ---------------------------------------------------------
        function runLogicGeneralHop(self)
            % COMMUNICATION LOGIC ---------------------
            % Taken care of in hopCountPropagation() below

            % MOVEMENT LOGIC ---------------------
            % None
         
            % --------------------------
            % Debug display:
            % Set text to show hop counts to all locations
            self.showtext = true;
            [sorted_nodes, sort_index] = sort(self.hop_origins);
            sorted_hops = self.hop_counts(sort_index);          
            if(~isempty(self.hop_origins))
                % Print out all hop count information
                combinedMatrix = [reshape(sorted_nodes,3,1), reshape(sorted_hops,3,1)];
                self.text = sprintf('[%d, %d]\n', combinedMatrix');
                % Set the color according to some rules
                self.out_color = [0,0,0];% Put Something Here
            else
                self.text = "-";
            end

            % Uncomment this block when you're ready to do localization
            % % if(self.tick == 30)
            % %     self.position_estimate = [0, 0];
            % % end
            % % if(self.tick>30)
            % %     % Estimate using gradient descent
            % %     % Seed Locations
            % %     sl1 = self.param.sl1;
            % %     sl2 = self.param.sl2;
            % %     sl3 = self.param.sl3;
            % % 
            % %     [sorted_nodes, sort_index] = sort(self.hop_origins);
            % %     hops = self.hop_counts(sort_index);   
            % % 
            % %     % Calculate the estimated distances from the seed locations
            % %     ds1 = 0;% Put Something Here
            % %     ds2 = 0;% Put Something Here
            % %     ds3 = 0;% Put Something Here
            % % 
            % %     % Calculate different options for position
            % %     pe = self.position_estimate;
            % %     pex = 0;% Put Something Here
            % %     pey = 0;% Put Something Here
            % % 
            % %     % Calculate errors
            % %     % ------
            % % 
            % %     % Update estimate
            % %     % ------
            % % 
            % %     % Print position estimates
            % %     self.text = sprintf("p=(%d, %d)",pe(1), pe(2));
            % % end
        end
        % ---------------------------------------------------------
        function runLogicFlocking(self)
            self.showtext = false;
            
            if(~isempty(self.comm_in))
                % Get the direction to and distances from others
                [directions, distances] = self.getDirAndDist();
                % (3.2) Cohesion ----------------------
                vec_cohesion = [0, 0];
                for(ii = 1:length(self.comm_in))
                    vec_cohesion = 1;% Put Something Here
                end
                % limit the size of the contribution
                if(norm(vec_cohesion)>1)
                    vec_cohesion = vec_cohesion / norm(vec_cohesion);
                end
                 
                % (3.3) Separation --------------------
                two_rad_dist = 2;
                vec_separation = [0, 0];
                for(ii = 1:length(self.comm_in))
                    vec_separation = 1;% Put Something Here
                end
                % limit the size of the contribution
                if(norm(vec_separation)>1)
                    vec_separation = vec_separation / norm(vec_separation);
                end


                % (3.4) Alignment ---------------------
                vec_alignment = [0, 0];
                for(ii = 1:length(self.comm_in))
                    vec_alignment = 1;% Put Something Here
                    % Hint: make sure you are diong the alignment
                    % adjustment in the right direction!
                end
                if(norm(vec_alignment)>1)
                    vec_alignment = vec_alignment/norm(vec_alignment);
                end
                % Only care about turning direction for alignment vector
                vec_alignment(1) = 0;

                % Synthesis ---------------------------
                wt_cohesion = 0;% Put Something Here
                wt_separation = 0;% Put Something Here
                wt_alignment = 0;% Put Something Here
                movement_vector = 0;% Put Something Here

                movement_vector = movement_vector / norm(movement_vector);
                
                % Catch errors
                if(any(isnan(movement_vector)))
                    movement_vector = [1, 0];
                end
                
                % Can't move backwards
                movement_vector(1) = max(movement_vector(1), 0);

                always_move = 0.75;
                self.out_move_forward = 5*(always_move + (1-always_move)* 1);% Put Something Here 
                self.out_move_spin = 0.1* 1;% Put Something Here 
                % fprintf("%d, %d\n", self.out_move_forward, self.out_move_spin);
            else
                % Move in direction of the orientation
                self.out_move_forward = 1;
                self.out_move_spin = 0;
            end
            
            % Create the message
            self.comm_out = msg_flock(self.in_compass);
        end


        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Communication stuff 
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        function clearCommIn(self)
            self.comm_in = [];
            self.global_in = [];
            self.new_comm_recieved = false;
            self.new_global_recieved = false;
        end

        function loadComm(self,msg_in)
            self.comm_in = [self.comm_in; msg_in];
            self.new_comm_recieved = true;
        end

        function loadGlobal(self, g_msg_in)
            self.global_in = [self.global_in; g_msg_in];
            self.new_global_recieved = true;
        end

        function [directions, distances] = getDirAndDist(self)
            % Get directions and distances to all messages
            directions = [];
            distances = [];
            if(self.new_comm_recieved&&(~isempty(self.comm_in)))
                distances = [self.comm_in.distance]';
                directions = reshape([self.comm_in.vec_direction_in],2,length(self.comm_in))';
            end
        end
        
        function [directions, distances] = getDirAndDistGlobal(self)
            % Get dir and distance to all  global messages
            directions = [];
            distances = [];
            if(self.new_global_recieved&&(~isempty(self.global_in)))
                distances = [self.global_in(1:end).distance]';
                directions = reshape([self.global_in(1:end).vec_direction_in],2,length(self.global_in))';
            end
        end
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Helper Functions
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % ---------------------------------------------------------
        % Hop Count Propagation
        function [observed_seed_IDs, observed_hop_counts] =  hopCountPropagation(self)
            if(self.new_comm_recieved)
                observed_seed_IDs = [];
                observed_hop_counts = [];

                for(ii = 1:length(self.comm_in))
                    % Gets the origins and hop counts for this particular
                    % message
                    seed_IDs_from_msg = self.comm_in(ii).hop_origins;
                    hop_to_seed_from_msg = self.comm_in(ii).hop_counts;

                    % General Case - Less intuitive but allows for
                    % arbitrary seed IDs and number of seeds

                    % Loop through all hop origins specified in this
                    % message (may be more than one)
                    for(which_hop = 1:length(seed_IDs_from_msg))
                        % For the specified hop count jj, find the new hop
                        % count to the seed specified by ho_index
                        hop_index = find(observed_seed_IDs==seed_IDs_from_msg(which_hop));

                        % We are now just looking at the particular hop
                        % count for a particular seed
                        if(hop_index)
                            % HINT: observed_hop_counts is the CURRENT hop
                            % count that the robot thinks it has
                            % hop_to_seed_from_msg is the NEW message that has
                            % been observed
                            observed_hop_counts(hop_index) = 1;% Put something Here 

                        else
                            % Add new information to the end of the list
                            observed_seed_IDs = [observed_seed_IDs,seed_IDs_from_msg(which_hop)];
                            observed_hop_counts = [observed_hop_counts, 00000 ];% We need to put the hop count of the newly-observed seed here
                        end
                    end
                end
            end
        end
   end
end

