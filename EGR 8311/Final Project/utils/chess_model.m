function results = chess_model(config, min_moves, hidden_layer_sizes, epochs, error_goal, grad_goal, val_goal, lambda)
    %%%%% configuration
    fprintf('\n============================================\n');
    fprintf('min_moves = %d, lambda = %.2e\n', min_moves, lambda);

    if config.use_draws, num_classes = 3; else, num_classes = 2; end

    %%%%% reading the data
    filename = 'games.csv';
    file = fullfile('data', filename); % finding the file (in data folder)
    data = readtable(file, 'TextType', 'string'); % read the data
    
    num_turns = data{:,1}; % number of turns for each game
    white_elo = data{:,2}; % white elo for each game
    black_elo = data{:,3}; % black elo for each game
    moves_raw = data{:,4}; % move string for each game
    winner = strtrim(data{:,5}); % winner for each game
    
    %%%%% filtering games by number of turns
    if config.use_draws, valid_index = num_turns >= min_moves; else, valid_index = (num_turns >= min_moves) & (winner ~= 'draw'); end
    
    white_elo = white_elo(valid_index);
    black_elo = black_elo(valid_index);
    moves_raw = moves_raw(valid_index);
    winner = winner(valid_index);
    
    num_games = length(winner); % total number of data points
    fprintf('\nnum_games = %d\n', num_games);
    
    %%%%% encoding the different classes of data
    targets = zeros(num_classes, num_games);
    
    for i = 1:num_games
        switch winner(i)
            case 'white'
                if config.use_draws, targets(:,i) = [1; 0; 0]; else, targets(:,i) = [1; 0]; end
            case 'black'
                if config.use_draws, targets(:,i) = [0; 1; 0]; else, targets(:,i) = [0; 1]; end
            otherwise
                targets(:, i) = [0; 0; 1]; % only applicable in case of draw
        end
    end
    fprintf('num_white = %d, ', sum(targets(1,:)));
    fprintf('num_black = %d, ', sum(targets(2,:)));
    fprintf('num_draw = %d\n', num_games - sum(targets(1,:)) - sum(targets(2,:)));
    
    %%%%% encoding the moves
    move_strings = strings(num_games, min_moves);
    
    for i = 1:num_games
        tokens = split(moves_raw(i)); % splitting data into individual move tokens
        tokens = tokens(tokens ~= ""); % eliminating all empty tokens        
        tokens = tokens(1:min_moves); % only taking up to min_moves
        move_strings(i,:) = tokens'; % assigning to move data
    end
    % move_strings % printing (for testing)

    move_features = encode_moves(config, move_strings);
    % move_features % printing (for testing)
    
    %%%%% sacling the data
    elo = white_elo - black_elo;

    if config.old_encode
        elo = (elo - mean(elo(:))) / std(elo(:)); % normalizing elo data
        move_features = (move_features - mean(move_features(:))) / std(move_features(:)); % normalizing move data
    else
        elo = double(elo > 0); % convert to binary inputs
    end
    
    %%%%% create input vector
    if config.use_ratings, inputs = [elo move_features]'; else, inputs = move_features'; end

    %%%%% splitting data for training and testing
    cv = cvpartition(num_games, 'HoldOut', 0.3); % splitting data 70/30
    train_index = training(cv);
    val_index = test(cv);
    
    input_train = inputs(:,train_index);
    target_train = targets(:,train_index);
    
    input_val = inputs(:,val_index);
    target_val = targets(:,val_index);
    
    %%%%% creating the network
    if config.dynamic_layers
        hidden_layer_sizes = max(1, round(0.5 * length(inputs(:,1))));
        fprintf('\nhidden_layer_size = %d\n', hidden_layer_sizes(1));
    end

    net = patternnet(hidden_layer_sizes);

    net.inputs{1}.processFcns = {}; % remove built-in data normalization
    
    for i = 1:length(hidden_layer_sizes) % setting activation function for layers
        if config.old_encode, net.layers{i}.transferFcn = 'tansig'; else, net.layers{i}.transferFcn = 'poslin'; end
    end

    net.trainFcn = 'trainrp'; % setting training function (backpropigation)
    
    net.trainParam.epochs = epochs; % setting epoch goal
    net.trainParam.min_grad = grad_goal; % setting gradient
    net.trainParam.goal = error_goal; % setting error goal
    if isequal(val_goal, ''), net.divideFcn = val_goal; else, net.trainParam.max_fail = val_goal; end % setting validation goal
    net.performParam.regularization = lambda; % setting regularization (0--1)
    
    net = train(net,input_train,target_train); % training the network
    % view(net) % visualizing the network
    
    %%%%% test network on validation data
    output_val = net(input_val);
    
    [~, predicted] = max(output_val, [], 1); % find predicted indices for each class
    [~, actual] = max(target_val, [], 1); % find actual indices for each class
    
    [conf_matrix, accuracy, precision, recall, f1] = classification_metrics(predicted, actual, num_classes);
    
    %%%%% returning results for analysis
    results.conf_matrix = conf_matrix;
    results.accuracy = accuracy;
    results.precision = precision;
    results.recall = recall;
    results.f1 = f1;
    results.net = net;
end