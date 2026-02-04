classdef robot_parameters < handle
    
    properties
        % Robot properties
        robot_radius = 1;

        desired_distance_from_others = 4;

        comm_range = 10

        % Parameters for the various parts of the assignment
        planet_orbit_distance = 5;
        
        % Roles
        % Part 1a
        role_part1a     = 100;

        role_sun        = 110;
        role_planet     = 111;

        % Roles for Part 2
        role_general    = 200;
        role_seed_1     = 201;
        role_seed_2     = 202;
        role_seed_3     = 203;

        % Roles for Part 3
        role_flocking   = 300;

        % Physical properties
        speed_cap = 1;

        % Seed locations
        sl1 = [-15, -15];
        sl2 = [10, -15];
        sl3 = [-15, 10];
    end

    methods
        function self = robot_parameters()
            % Nothing. Keep all as default
        end
    end
end