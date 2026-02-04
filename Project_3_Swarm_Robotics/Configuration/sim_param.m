classdef sim_param < handle
    %UNTITLED Summary of this class goes here
    %   Detailed explanation goes here

    properties
        dt
        robot_radius
        light_location
        number_of_simulation_steps
        drawxlim = [-20,20];
        drawylim = [-20,20];
    end

    methods
        function self = sim_param()
            % Initialize defaults
            % General
            self.dt = 0.1;

            
            % Environment Properties
            self.light_location = [0,0];

            % General configuration
            self.number_of_simulation_steps = 500;

            self.drawxlim = [-20,20];
            self.drawylim = [-20,20];
        end
    end
end