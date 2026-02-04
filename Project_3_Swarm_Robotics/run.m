%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% ME625 Swarm Robotic  Simulator
% Author: Petras Swissler
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Boilerplate
clc; clear all; close all;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Program environment configuration
addpath('Graphics\');
addpath('Handlers\');
addpath('Robot\');
addpath('Configuration\');
addpath('Helpers\')

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Debug stuff
debug_animate = 1;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Profiler Stuff
% profile off
% profile on
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
param = sim_param();
robot_param = robot_parameters();
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initialize the system
% Comment and uncomment this to change things
robot_array = placeRobots_1a(robot_param);
% robot_array = placeRobots_1b(robot_param);
% robot_array = placeRobots_2a(robot_param);
% robot_array = placeRobots_2b(robot_param);
% robot_array = placeRobots_2c(robot_param);
% robot_array = placeRobots_3i(robot_param);

% Initialization stuff
script_drawWorld
exit_condition = false;
simstep = 0;

% Video begin
% filename = video_file_part_xx
% video_init;

while(~exit_condition)
    for(rr = 1:length(robot_array))
        % For extra credit:
% %         % Load in the light location
% %         vec_light = param.light_location-robot_array(rr).position;
% % 
% %         robot_array(rr).light_heading = ...
% %                 wrapToPi(atan2(vec_light(2), vec_light(1))-...
% %                     robot_array(rr).orientation);

        % Run the robot logic
        robot_array(rr).runLogic()

        % Part 2.d: you'll have to add some more code but this should give
        % you a good start on things
        % position_estimate = robot_array(rr).logic.position_estimate;
        % true_position = robot_array(rr).position;
    end

    % Make all of the communication happen
    communication_handler(robot_array, robot_param.comm_range);

    movement_handler(robot_array, param.dt, robot_param.robot_radius);

    % Periodic Updates
    simstep = simstep + 1;

    if(mod(simstep, debug_animate)==0)
        clearDisplay();
        script_drawWorld;
        simstep

        % video_addFrame;
    end

   if(simstep > param.number_of_simulation_steps)
       exit_condition = true;
   end

end

% % script_draw_motion_paths
% video_end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Profiler
% profile report