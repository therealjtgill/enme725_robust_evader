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

    if exit_flag <=0
        evader_color = 'r';
        pursuer_color = 'r';
        plot(pursuer_init(1), pursuer_init(2), 'rx', 'MarkerSize', 10, 'LineWidth', 2);hold on;
    else
        plot(pursuer_init(1), pursuer_init(2), 'gx', 'MarkerSize', 10, 'LineWidth', 2);
    end


   
    

    xline(0, '--k', 'LineWidth', 1);
    yline(0, '--k', 'LineWidth', 1);
    xlim([-3 3])
    ylim([-3 3])
    fontsize(18,"points")
    drawnow;
    pause(0.05);


    
   
end
