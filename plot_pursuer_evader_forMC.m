%% Plotting function
function plot_pursuer_evader_forMC(X, U, T, R_avoid, pursuer_init, pursuerMaxSpeed,exit_flag)
    figure(2)

    hold on;
    N = length(U);
    tX = linspace(0,T,N+1);
    tU = linspace(0,T,N);
    dt = T / N;
   

    pursuer_pos = [];
    % Sampled drone locations

    positions = X(1:2, :);
    rpy_rads = X(3, :);
    plot(positions(1,1), positions(2,1),'ro','MarkerSize', 10, 'LineWidth', 2)

    % pursuer_pose = pursuer_init;
    % pursuer_poses = [];
    % for k = 1:N
    %     pursuer_pose = updatePursuerPose(pursuer_pose, X(:, k), pursuerMaxSpeed, U(2,k), dt);
    %     pursuer_poses = [pursuer_poses pursuer_pose];
    % 
    % end
    
    if exit_flag <=0
        evader_color = 'r';
        pursuer_color = 'r';
        plot(pursuer_init(1), pursuer_init(2), 'rx', 'MarkerSize', 10, 'LineWidth', 2);hold on;
    else
        plot(pursuer_init(1), pursuer_init(2), 'gx', 'MarkerSize', 10, 'LineWidth', 2);
    end


   
    
    % scatter(positions(1, :), positions(2, :),[],pursuer_color);hold on;
    % 
    % pursuer_positions = pursuer_poses(1:2, :);
    % pursuer_rpy_rads = pursuer_poses(3, :);
    % 
    % scatter(pursuer_positions(1, :), pursuer_positions(2, :),[],evader_color);
    % p = nsidedpoly(1000, 'Center', c_avoid', 'Radius', R_avoid);
    % plot(p, 'FaceColor', 'r')
    xline(0, '--k', 'LineWidth', 1);
    yline(0, '--k', 'LineWidth', 1);
    xlim([-3 3])
    ylim([-3 3])
    fontsize(18,"points")

    % distances = [];
    % for k = 1:N
    %     distances = [distances norm(pursuer_poses(1:2, k) - positions(:, k))];
    % end
    % 
    % 
    % figure(3);
    % plot(distances);
    % title("distances");
    % 
    % suffix = 'init';
    
hold on;
   
end
