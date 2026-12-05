%% Plotting function
function plot_pursuer_evader_results(X_evader, U_evader, X_pursuer, T, R_avoid, suffix, make_movie_plots)
    N = length(U_evader);
    % tX = linspace(0,T,N+1);
    tU = linspace(0,T,N);
    % dt = T / N;
    
    % commands
    figure(1)
    subplot(2,1,1)
    stairs(tU, U_evader(1, :),'LineWidth',3); grid on;
    ylabel('Evader speed command');
    xlabel('time');
    
    subplot(2,1,2)
    stairs(tU, U_evader(2, :),'LineWidth',3); grid on;
    ylabel('Evader angular speed command');
    xlabel('time');
    
    % Sampled evader locations
    figure(2)

    evader_positions = X_evader(1:2, :);
    evader_angles = X_evader(3, :);
    % 
    % pursuer_pose = pursuer_init;
    % pursuer_poses = [];
    % for k = 1:N
    %     pursuer_pose = updatePursuerPose(pursuer_pose, X_evader(:, k), pursuerMaxSpeed, U(2,k), dt);
    %     pursuer_poses = [pursuer_poses pursuer_pose];
    % end

    scatter(evader_positions(1, :), evader_positions(2, :)); hold on;
    
    pursuer_positions = X_pursuer(1:2, :);
    pursuer_angles = X_pursuer(3, :);

    scatter(pursuer_positions(1, :), pursuer_positions(2, :));
    % p = nsidedpoly(1000, 'Center', c_avoid', 'Radius', R_avoid);
    % plot(p, 'FaceColor', 'r')
    
    fontsize(18,"points")

    distances = [];
    for k = 1:N
        distances = [distances norm(pursuer_positions(:, k) - evader_positions(:, k))];
    end


    figure(3);
    plot(distances);
    title("distances");

    if make_movie_plots == 1
        figure(4);
        evader_x_max = max(evader_positions(1,:));
        evader_y_max = max(evader_positions(2,:));
        evader_x_min = min(evader_positions(1,:));
        evader_y_min = min(evader_positions(2,:));
        pursuer_x_max = max(pursuer_positions(1,:));
        pursuer_y_max = max(pursuer_positions(2,:));
        pursuer_x_min = min(pursuer_positions(1,:));
        pursuer_y_min = min(pursuer_positions(2,:));
    
        box_min = min([evader_x_min, evader_y_min, pursuer_x_min, pursuer_y_min]);
        box_max = max([evader_x_max, evader_y_max, pursuer_x_max, pursuer_y_max]);

        for k = 1:N
            clf;
    
            evader_heading_points = [evader_positions(:,k), evader_positions(:,k) + headVec(evader_angles(k))/3];
            pursuer_heading_points = [pursuer_positions(:, k), pursuer_positions(:, k) + headVec(pursuer_angles(k)) / 3];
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
