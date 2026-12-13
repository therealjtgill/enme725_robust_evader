%% Plotting function
function plot_pursuer_evader_forMC(poses,exit_flags,evader_pose_init)
    figure(2)

    hold on;



    plot(evader_pose_init(1), evader_pose_init(2),'ro','MarkerSize', 10, 'LineWidth', 2)

    % plot(poses(1,:), poses(2,:), ['x', pursuer_color], 'MarkerSize', 10, 'LineWidth', 2);hold on;

    for i = 1:size(poses,2)
    
        if exit_flags(i) == -2
            pursuer_color = 'r';
        else
            pursuer_color = 'g';
        end

        plot(poses(1,i), poses(2,i), ['x', pursuer_color], 'MarkerSize', 10, 'LineWidth', 2);hold on;
    end


    xline(0, '--k', 'LineWidth', 1);
    yline(0, '--k', 'LineWidth', 1);
    fontsize(18,"points")
    drawnow;
    pause(0.05);


    
   
end
