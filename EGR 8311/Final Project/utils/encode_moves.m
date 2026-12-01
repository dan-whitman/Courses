function move_features = encode_moves(config, move_strings)
    %%%%% initialize variables
    [num_games, min_moves] = size(move_strings);

    %%%%% setting up move matrix
    for i = 1:min_moves
        move_strings(:,i) = pad(move_strings(:,i), 'left', char(0)); % padding moves
    end
    max_lengths = strlength(move_strings(1,:)); % find length of each move

    move_features = cell(num_games, min_moves);

    %%%%% encoding moves
    for i = 1:num_games
        if ~config.old_encode % new method
            for j = 1:min_moves
                values = double(char(move_strings(i,j))); % character ASCII binary values
                bases = 2.^(0:7:(7*max_lengths(j)-1)); % bases to shift each character binary value to prevent overlap
                hash = uint64(sum(bases.*values)); % creating the hash
                move_features{i,j} = bitget(hash, 1:(7*max_lengths(j))); % assigning binary features
            end

        else % old method
            for j = 1:min_moves
                move_features{i,j} = sum(double(char(move_strings(i,j)))); % sum ASCII binary values
            end
        end
    end
    move_features = cell2mat(move_features);

    %%%%% verifying hash uniqueness for new method (can comment)
    % move_tests = move_strings(:); hashes = zeros(length(move_strings),1);
    % 
    % for j = 1:length(move_tests)
    %     values = double(char(move_tests(j))); % character binary values
    %     bases = 2.^(0:7:(7*max_lengths(end)-1)); % bases to shift each character binary value to prevent overlap            
    %     hashes(j) = uint64(sum(bases.*values)); % creating hash
    % end
    % move_test = unique(move_tests);
    % hashes = unique(hashes);
    % 
    % tlength = length(move_tests)
    % flength = length(hashes)
end