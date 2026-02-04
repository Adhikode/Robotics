classdef msg_flock
    % This class is basically a container for messages that robots send to
    % each other. 

    properties
        distance
        vec_direction_in

        random_number;

        move_direction = [1, 0];

        % Other logic variables
        from_id  = [];
    end

    methods
        function self = msg_flock(move_direction)
            self.move_direction = move_direction;
        end

        function self = addDistanceInfo(self, distance, vec_direction_in)
            self.distance = distance;
            self.vec_direction_in = vec_direction_in;
        end
        % % % % 
        % % % % function self = sortHopsByID(self)
        % % % %     [self.hop_origins, idx] = sort(self.hop_origins);
        % % % %     self.hop_counts = self.hop_counts(idx);
        % % % % end
    end
end