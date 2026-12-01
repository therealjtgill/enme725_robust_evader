%% heading vector anonymous function
% headVec = @(th) [cos(th);sin(th)];
function [hvec] = headVec(theta)
    hvec = [cos(theta); sin(theta)];
end


%% Parallel Navigation
function [up] = parallelNavigation(pp,sp,ee,se,ue)
    %nav
    %   Input(s):
    %       pp = pursuer position (2x1)
    %       sp = pursuer speed (1x1)
    %       ee = evader position (2x1)
    %       se = evader speed (1x1)
    %       ue = evader direction/heading/unit-vector (2x1)
    %
    %   Output(s):
    %       up = pursuer direction/heading/unit-vector reference/command (2x1)
    
    % First we need to find the direction of the line of sight...error
    % direction
    ll = (pp-ee);
    
    % Normalize/versor
    ul = ( 1/norm(ll) )*ll;
    
    % Need the closing rate
    aa = 1;
    bb = -2*se*dot(ue,ul,1);
    cc = -(sp^2-se^2);
    
    sl = (1/2/aa)*( -bb + sqrt(bb^2-4*aa*cc) );
    
    
    % Calculate the pursuer direction according to parallel nav
    up = (1/sp)*(se*ue-sl*ul);

end

%% pursuer state function

function pursuerPose_next = updatePursuerPose(pursuerPose,evaderPose,dt)
    pursuerMaxSpeed = 0.3;
    evaderMaxSpeed = 0.3;
    maxRotRate = 3*pi;
    controlGain = 2*pi;
    S = [0,1;-1,0];

    pNavPursuerVelRef = pursuerMaxSpeed*parallelNavigation(pursuerPose(1:2),pursuerMaxSpeed,evaderPose(1:2),evaderMaxSpeed,headVec(evaderPose(3)));
    pursuerHeading = headVec(pursuerPose(3));
    pursuerSpeed = sum(pursuerHeading.*pNavPursuerVelRef);
    pursuerTurnRate = controlGain*sum((S.'*pursuerHeading).*pNavPursuerVelRef);
    % Saturate rates if necessary
    pursuerSpeed(abs(pursuerSpeed)>pursuerMaxSpeed) = sign(pursuerSpeed(abs(pursuerSpeed)>pursuerMaxSpeed)).*pursuerMaxSpeed;
    pursuerTurnRate(abs(pursuerTurnRate)>maxRotRate) = sign(pursuerTurnRate(abs(pursuerTurnRate)>maxRotRate))*maxRotRate;
    
    pursuerVel = [...
        pursuerSpeed.*pursuerHeading(1);
        pursuerSpeed.*pursuerHeading(2);
        zeros(size(pursuerSpeed))] + [0;0;1]*pursuerTurnRate;
    
    % Integrate
    pursuerPose_next = pursuerPose + dt*pursuerVel;
    
    %Wrap angle
    pursuerPose_next(3) = atan2(sin(pursuerPose_next(3)),cos(pursuerPose_next(3)));

end


%% loopty loop

dt = 0.1;
pursuerPoseInit = [0; 5; 0;];
evaderPoseInit = [-10; 0; 0;];

pursuerPose = pursuerPoseInit;
evaderPose = evaderPoseInit;

evaderSpeed = 0.3;
pursuerMaxSpeed = 0.3;
maxRotRate = 3*pi;

pursuerPoses = [];
evaderPoses = [];

for i = 1:1000
    pursuerPose = updatePursuerPose(pursuerPose, evaderPose, dt);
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
