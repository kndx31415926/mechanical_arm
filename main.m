function main()
    % Step 1: Generate the random parameters matrix
    n=200;
    params_matrix = RandomNumberGeneration(n);
    
    % Step 2: Loop through each row of params_matrix
    for i = 1:size(params_matrix, 1)
        % Call DatasetGeneration with the current row
        DatasetGeneration(params_matrix(i, :));
    end
    cleandata();
end

