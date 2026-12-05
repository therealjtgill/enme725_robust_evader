%% Plotting function
function plot_pursuer_evader_results(X, U, T, R_avoid, pursuer_init, pursuerMaxSpeed, evaderMaxSpeed, suffix, make_movie_plots)
    N = length(U);
    tX = linspace(0,T,N+1);
    tU = linspace(0,T,N);
    dt = T / N;
    
    % commands
    figure(1)
    subplot(2,1,1)
    stairs(tU,U(1, :),'LineWidth',3); grid on;
    ylabel('$u$','Interpreter','latex')
    xlabel('time')
    
    subplot(2,1,2)
    stairs(tU,U(2, :),'LineWidth',3); grid on;
    ylabel('$u$','Interpreter','latex')
    xlabel('time')
    
    % Sampled drone locations
    figure(2)

    positions = X(1:2, :);
    rpy_rads = X(3, :);
    
    pursuer_pose = pursuer_init;
    pursuer_poses = [];
    for k = 1:N
        pursuer_pose = updatePursuerPose(pursuer_pose, X(:, k), pursuerMaxSpeed, U(2,k), dt);
        pursuer_poses = [pursuer_poses pursuer_pose];
    end

    scatter(positions(1, :), positions(2, :)); hold on;
    
    pursuer_positions = pursuer_poses(1:2, :);
    pursuer_rpy_rads = pursuer_poses(3, :);

    scatter(pursuer_positions(1, :), pursuer_positions(2, :));
    % p = nsidedpoly(1000, 'Center', c_avoid', 'Radius', R_avoid);
    % plot(p, 'FaceColor', 'r')
    
    fontsize(18,"points")

    distances = [];
    for k = 1:N
        distances = [distances norm(pursuer_poses(1:2, k) - positions(:, k))];
    end


    figure(3);
    plot(distances);
    title("distances");

    if make_movie_plots == 1
        figure(4);
        evader_x_max = max(positions(1,:));
        evader_y_max = max(positions(2,:));
        evader_x_min = min(positions(1,:));
        evader_y_min = min(positions(2,:));
        pursuer_x_max = max(pursuer_positions(1,:));
        pursuer_y_max = max(pursuer_positions(2,:));
        pursuer_x_min = min(pursuer_positions(1,:));
        pursuer_y_min = min(pursuer_positions(2,:));
    
        box_min = min([evader_x_min, evader_y_min, pursuer_x_min, pursuer_y_min]);
        box_max = max([evader_x_max, evader_y_max, pursuer_x_max, pursuer_y_max]);

        for k = 1:N
            clf;
    
            evader_heading_points = [positions(:,k), positions(:,k) + headVec(rpy_rads(k))/3];
            pursuer_heading_points = [pursuer_positions(:, k), pursuer_positions(:, k) + headVec(pursuer_rpy_rads(k)) / 3];
            plot(evader_heading_points(1, :), evader_heading_points(2, :), 'white'); hold on;
            plot(pursuer_heading_points(1, :), pursuer_heading_points(2, :), 'white'); hold on;
            scatter(positions(1,k), positions(2,k)); hold on;
            scatter(pursuer_positions(1,k), pursuer_positions(2,k));
    
            xlim([box_min,box_max]);
            ylim([box_min,box_max]);
            exportgraphics(gcf, 'pursuer_evader_' + string(suffix) + string(k) + '.png', 'Resolution', 300);
            % pause(0.1);
        end
    end
end
