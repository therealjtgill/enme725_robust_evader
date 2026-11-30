


% Parallel Navigation
function [up] = parallelNavigation(pp,sp,ee,se,ue)
%stochasticparallelnavemulate The continuous Euclidean version of parallel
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

function pursuerPose_next = updatePursuerState(pursuerPose,evaderPose,dt)

pNavPursuerVelRef = pursuerMaxSpeed*parallelNavigation(pursuerPose(1:2),pursuerMaxSpeed,evaderPose(1:2),evaderMaxSpeed,headVec(evaderPose(3)));
pursuerHeading = headVec(pursuerPose(3));
pursuerSpeed = sum(pursuerHeading.*pNavPursuerVelRef);
pursuerTurnRate = controlGain*sum((S.'*pursuerHeading).*pursuerVelRef);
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
pursuerPose_next(3) = atan2(sin(pursuerPose_next(3),cos(pursuerPose_next(3))));

end




%% 