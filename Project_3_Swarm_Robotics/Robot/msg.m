classdef msg
    % This class is basically a container for messages that robots send to
    % each other. 

    properties
        distance
        vec_direction_in

        random_number;

        % Hop Count Stuff
        hop_origins = [];
        hop_counts = [];
        signature = [];

        % Other logic variables
        from_id  = [];
    end

    methods
        function self = msg(hop_origin, hop_count, from_id)
            self.hop_origins = reshape(hop_origin,length(hop_origin),1);
            self.hop_counts = reshape(hop_count,length(hop_count),1);
            self.random_number = randi(100);
            
            self.from_id = from_id;
        end

        function self = addDistanceInfo(self, distance, vec_direction_in)
            self.distance = distance;
            self.vec_direction_in = vec_direction_in;
        end

        function self = sortHopsByID(self)
            [self.hop_origins, idx] = sort(self.hop_origins);
            self.hop_counts = self.hop_counts(idx);
        end
    end
end