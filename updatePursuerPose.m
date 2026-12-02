%% pursuer pose update function
function pursuerPose_next = updatePursuerPose(pursuerPose,evaderPose,pursuerMaxSpeed, evaderMaxSpeed, dt)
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
    
    dynamics = @(x, u) [u(1)*cos(x(3)); u(1)*sin(x(3)); u(2)];

    pursuerVel = [...
        pursuerSpeed*pursuerHeading(1);
        pursuerSpeed*pursuerHeading(2);
        0
    ] + [0;0;1]*pursuerTurnRate;
    
    % Integrate
    % pursuerPose_next = pursuerPose + dt*pursuerVel;
    k1 = dynamics(pursuerPose, [pursuerSpeed; pursuerTurnRate]);
    k2 = dynamics(pursuerPose + k1 * dt/2, [pursuerSpeed; pursuerTurnRate]);
    k3 = dynamics(pursuerPose + k2 * dt/2, [pursuerSpeed; pursuerTurnRate]);
    k4 = dynamics(pursuerPose + k3 * dt, [pursuerSpeed; pursuerTurnRate]);
    
    pursuerPose_next = pursuerPose + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);

    %Wrap angle
    pursuerPose_next(3) = atan2(sin(pursuerPose_next(3)),cos(pursuerPose_next(3)));

end
