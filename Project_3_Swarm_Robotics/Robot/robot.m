classdef robot < handle
    % This is the robot class that contains robot properties and
    % abstracts away the implementation details

    properties
        param = [];
        % Physical Properties
        position = [0,0]; % x/y position
        orientation = [0]; % radians

        % History stuff
        position_history = [];
        
        % Robot properties
        radius = 1;
        lw = 2

        % Outputs
        out_forward = 0;
        out_spin = 0;
        % out_move = [0, 0]
        out_color = [0,0,0] % RGB

        % Inputs
        light_heading  =   0;

        % Communication
        comm_out    = [];
        comm_in     = [];
        comm_in_index = 0;

        global_in = [];
        global_out = [];

        % Other objects
        logic 
    end

    methods
        function self = robot(initial_position, orientation, role, id)
            self.position = initial_position;
            self.orientation = orientation;
            self.logic = robot_logic(role, id);
            self.radius = 1;
            self.param = robot_parameters();
        end

        function runLogic(self)
            self.logic.loadComm(self.comm_in(1:self.comm_in_index));
            self.logic.loadGlobal(self.global_in);
            [self.out_forward, self.out_spin] = ...
                self.logic.runLogic(self.light_heading, wrapToPi(self.orientation-pi/2));
            self.orientation = self.out_spin + self.orientation; %atan2(self.out_move(2), self.out_move(1));
            self.comm_out = self.logic.comm_out;
            
            % No global out for network robots
            if(self.logic.role ~= self.logic.param.role_general)
                self.global_out = self.logic.global_out;
            end

            self.updatePoseHistory();
        end

        function drawSelf(self)
            % Draws a representation of the robot
            % Main Robot
            circle_x_coords = self.radius*cos(0:pi/8:(2*pi)) + self.position(1);
            circle_y_coords = self.radius*sin(0:pi/8:(2*pi)) + self.position(2);
            line_x_coords = self.position(1) + [0, cos(self.orientation)];
            line_y_coords = self.position(2) + [0, sin(self.orientation)];

            hold on
            plot(circle_x_coords, circle_y_coords, '-', 'Color', self.logic.out_color, 'LineWidth',self.lw);
            plot(line_x_coords, line_y_coords, '-', 'Color', self.logic.out_color, 'LineWidth',self.lw);

            if(self.logic.showtext)
                text(self.position(1), self.position(2)+1.5, self.logic.text);
            end
        end

        function clearCommIn(self)
%             self.comm_in = [];
            self.comm_in_index = 0;
            self.global_in = [];
        end

        function loadCommIn(self, new_comm_in)
            self.comm_in_index = self.comm_in_index + 1;
            try
                self.comm_in(self.comm_in_index) = new_comm_in;
            catch
                self.comm_in = [self.comm_in; new_comm_in];
            end
        end

        function loadGlobalIn(self, global_messages_in)
            self.global_in = global_messages_in;
        end

        function updatePoseHistory(self)
            % Slows stuff down too much
% %             self.position_history = [self.position_history; self.position];
        end
    end
end