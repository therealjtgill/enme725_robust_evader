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
    
    disc = bb^2 - 4*aa*cc;
    % if (disc < 0)
    %     up = -ul;
    % else
    %     sl = (1/2/aa)*( -bb + sqrt(disc) );
    %     % Calculate the pursuer direction according to parallel nav
    %     up = (1/sp)*(se*ue-sl*ul);
    % end

    up = -ul;
end
