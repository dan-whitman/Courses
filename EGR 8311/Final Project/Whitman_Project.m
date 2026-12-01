%%%%% EGR 8311 Capstone Project
% Daniel Whitman

%%%%% Chess Prediction NN
% Uses game data (elos, moves, winner) to try to predict the winner of a
% game based on the number of moves, the player elos, and the move
% sequence.
% 
% Model tuned using the number of layers/layer nodes, number of epochs,
% regularization, and stopping criteria. Uses MATLAB's built-in NN functions
% for implementation and training. 
%
% Goal is to determine how many moves are needed to accurately* predict the
% winner of a chess game.

%%%%% configuration
clear, close all;
% clc;

seed = 8;
rng(seed); % setting rng seed for reproducability

addpath('data'); addpath('utils'); % adding directories

config.use_ratings = true; % (true) includes ratings as input, (false) only uses moves
config.use_draws = false; % (true) use draws in data, (false) exclude draws
config.dynamic_layers = false; % (true) change layer size based on input, (false) use manual layers
config.old_encode = false; % (true) uses old method, (false) uses new method

%%%%% select model testing parameters
min_moves = [0 2 10 20 30 50]; % min moves to test for each model
hidden_layer_sizes = [10 10]; % array for each hidden layer and number of nodes
epochs = 200; % number of training epochs
error_goal = 1e-2; % training error goal for NN
grad_goal = 1e-12; % gradient goal for NN
val_goal = ''; % validation check goal for NN ('' to skip validation during training)
lambdas = [0 0.01 0.15 0.3 0.5 0.92]; % regularization constants (range 0--1 for MATLAB function)

%%%%% setup
[min_moves, sort_index, ~] = unique(min_moves);
lambdas = lambdas(sort_index);

if ~config.use_ratings, lambdas = lambdas(min_moves ~= 0); min_moves = min_moves(min_moves ~= 0); end
num_models = length(min_moves);

if config.use_draws, num_classes = 3; else, num_classes = 2; end

%%%%% collecting the results
accuracy = zeros(num_models, num_classes+1);
precision = zeros(num_models, num_classes+1);
recall = zeros(num_models, num_classes+1);
f1 = zeros(num_models, num_classes+1);
conf_matrix = zeros(num_classes, num_classes, num_models);

%%%%% creating and testing the model for each scenario
fprintf('=========== CHESS MODEL TRAINING ===========\n');
fprintf('old = %s, ratings = %s, draws = %s, dynamic = %s\n', ...
    string(config.old_encode), string(config.use_ratings), string(config.use_draws), string(config.dynamic_layers));

for i = 1:num_models
    results = chess_model(config, min_moves(i), hidden_layer_sizes, epochs, error_goal, grad_goal, val_goal, lambdas(i));

    accuracy(i,:) = results.accuracy;
    precision(i,:) = results.precision;
    recall(i,:) = results.recall;
    f1(i,:) = results.f1;
    conf_matrix(:,:,i) = results.conf_matrix;
end

%%%%% viewing stuff
fprintf('\n============================================\n');

% confusion matrix
format bank % for better disp behavior
for i = 1:num_models
    fprintf('Confusion matrix (moves = %d):\n', min_moves(i))
    disp([conf_matrix(:,:,i), conf_matrix(:,:,i) / sum(sum(conf_matrix(:,:,i)))]) % gives both values and percentages
end
format short % reset disp bheavior

% NN architrcture
% view(results.net)

%%%%% comparing the results
subtitle = sprintf('seed = %d, epochs = %d, old = %s, ratings = %s, draws = %s, dynamic = %s', ...
    seed, epochs, string(config.old_encode), string(config.use_ratings), string(config.use_draws), string(config.dynamic_layers));

% scaled plot
figure('Color','w'); hold on; grid on;
plot(min_moves, accuracy(:,end), 'LineWidth', 2);
plot(min_moves, precision(:,end), 'LineWidth', 2);
plot(min_moves, recall(:,end), 'LineWidth', 2);
plot(min_moves, f1(:,end), 'LineWidth', 2);
xlabel('Num. of Considered Moves'); ylabel('Metric');
title('Classification Metrics for Models', subtitle);
legend({'acc', 'prec', 'rec', 'f1'}, 'Location', 'best');
hold off;

% full range plot
% figure('Color','w'); hold on; grid on;
% plot(min_moves, accuracy(:,end), 'LineWidth', 2);
% plot(min_moves, precision(:,end), 'LineWidth', 2);
% plot(min_moves, recall(:,end), 'LineWidth', 2);
% plot(min_moves, f1(:,end), 'LineWidth', 2);
% xlabel('Num. of Considered Moves'); ylabel('Metric'); ylim([0, 1]);
% title('Classification Metrics for Models (scaled)', subtitle);
% legend({'acc', 'prec', 'rec', 'f1'}, 'Location', 'best');
% hold off;

%%%%% printing table
fprintf('\nmoves --- acc ----- prec ---- rec ----- f1 -\n');
for i = 1:num_models
    fprintf('  %2d  |  %.3f  |  %.3f  |  %.3f  |  %.3f\n', min_moves(i), accuracy(i, end), precision(i, end), recall(i, end), f1(i, end));
end

fprintf('\n=========== FINISH MODEL TRAINING ==========\n');