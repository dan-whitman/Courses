function [conf_matrix, accuracy, precision, recall, f1] = classification_metrics(predicted, actual, num_classes)
    %%%%% initialize all metrics
    accuracy = zeros(num_classes, 1);
    precision = zeros(num_classes, 1);
    recall = zeros(num_classes, 1);
    f1 = zeros(num_classes, 1);

    conf_matrix = confusionmat(actual, predicted); % generate the confusion matrix
    
    %%%%% loop over all classes and generate metrics for each
    for i = 1:num_classes
        true_pos = conf_matrix(i,i); % number of true positives
        false_pos = sum(conf_matrix(:,i)) - true_pos; % number of false positives
        false_neg = sum(conf_matrix(i,:)) - true_pos; % number of false negatives
        true_neg = length(actual) - true_pos - false_pos - false_neg; % number of true negatives

        accuracy(i) = (true_pos + true_neg) / length(actual); % accuracy for class
        precision(i) = true_pos / max(1, (true_pos + false_pos)); % precision for class
        recall(i) = true_pos / max(1, (true_pos + false_neg)); % recall for class
        f1(i) = 2 * precision(i) * recall(i) / max(1e-12, precision(i) + recall(i)); % F1 for class
    end

    %%%%% averaging the results
    accuracy = [accuracy; mean(accuracy)];
    precision = [precision; mean(precision)];
    recall = [recall; mean(recall)];
    f1 = [f1; mean(f1)];
end