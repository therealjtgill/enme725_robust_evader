%% loopty loop

dt = 0.1;
pursuerPoseInit = [0; 5; 0;];
evaderPoseInit = [-10; 0; -pi/4;];

pursuerPose = pursuerPoseInit;
evaderPose = evaderPoseInit;

evaderSpeed = 0.3;
pursuerMaxSpeed = 0.3;
maxRotRate = 3*pi;

pursuerPoses = [];
evaderPoses = [];

for i = 1:1000
    pursuerPose = updatePursuerPose(pursuerPose, evaderPose, pursuerMaxSpeed, evaderSpeed, dt);
    % evader runs in a straight line
    vel_xy = [1; -1];
    vel_xy_unit = vel_xy / norm(vel_xy);
    evaderPose = evaderPose + [evaderSpeed * vel_xy_unit; 0]  * dt;
    % evader moves in a circle
    % evaderPose = evaderPose + [evaderSpeed * cos(evaderPose(3)); evaderSpeed * sin(evaderPose(3)); maxRotRate/40] * dt;

    pursuerPoses = [pursuerPoses pursuerPose];
    evaderPoses = [evaderPoses evaderPose];
end

pursuer_xs = pursuerPoses(1, :);
pursuer_ys = pursuerPoses(2, :);

evader_xs = evaderPoses(1, :);
evader_ys = evaderPoses(2, :);

figure;
title('pursuer and evader');
scatter(pursuer_xs, pursuer_ys); hold on;
scatter(evader_xs, evader_ys);
xlabel('x');
ylabel('y');
legend('pursuer position', 'evader position');
