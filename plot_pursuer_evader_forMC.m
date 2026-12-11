%% Plotting function
function plot_pursuer_evader_forMC(pose,exit_flag,evader_pose_init)
    figure(2)

    hold on;



    plot(evader_pose_init(1), evader_pose_init(2),'ro','MarkerSize', 10, 'LineWidth', 2)

    if exit_flag <=0
        pursuer_color = 'r';
    else
        pursuer_color = 'g';
    end

    plot(pose(1,:), pose(2,:), ['x', pursuer_color], 'MarkerSize', 10, 'LineWidth', 2);hold on;

   
    

    xline(0, '--k', 'LineWidth', 1);
    yline(0, '--k', 'LineWidth', 1);
    xlim([-3 3])
    ylim([-3 3])
    fontsize(18,"points")
    drawnow;
    pause(0.05);


    
   
end
