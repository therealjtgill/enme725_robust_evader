%% Monte Carlo
numTrials = 4;
pose =zeros(2,numTrials);
flags = zeros(numTrials, 1);

%% optimization parameters:
N = 100;
% dt = T / N;
t_min = 0.25;
t_max = 4;

nx = 3;
nu = 2;

% Boundary conditions
x0 = zeros(nx, 1);
xT = zeros(nx, 1);
x0(3) = pi/2;
xT(1) = -2;
xT(2) = 2;

u_vec = (xT(1:2) - x0(1:2)) / norm(xT(1:2) - x0(1:2));
xT(3) = atan2(u_vec(2), u_vec(1));
%% makin a grid



R_avoid = 0.3;

%% Optimizer settings
phase_1_options = optimoptions('fmincon', ...
    'Algorithm','sqp', ...
    'Display','iter', ...
    'MaxFunctionEvaluations',2e5, ...
    'display', 'none');

phase_2_options = optimoptions('fmincon', ...
    'Algorithm','sqp', ...
    'Display','iter', ...
    'MaxFunctionEvaluations',1e5, ...
    'display', 'none');

tic

evader_speed_min = 0;
evader_speed_max = 6.0;
pursuer_speed_max = 6.0;

evader_pose_init = [2.5;2.5;0];
grid = 1;
%number of points along each axis of the square
nbinsx = 5/grid;

% box scaling
jj = linspace(0.125,1,3);
%center +/-e gives the edge positions of the box
% u is spacing between points
u = linspace(-nbinsx/2, nbinsx/2, nbinsx);
e = repmat(nbinsx/2, 1, nbinsx);

points = evader_pose_init(1:2) + kron(jj, [u, u, -e, e; -e, e, u, u]);


z0 = zeros(nx * (N + 1) + nu * N + 1, 1);

% Initial guess: linear interpolation
for k = 0:N
    z0(nx*k + 1: nx*(k + 1)) = x0 + (k/N)*(xT-x0);
end

% Initialize all control inputs to a constant
z0(nx*(k + 1) + 1:end - 1) = 0;

% last entry in the decision variable is the scenario execution time
z0(end) = t_max;


[z_solo, ~, exit_flag, ~] = fmincon(@(z) min_time_cost(z, nx, nu), z0, [], [], [], [], [], [], @(z) dynamics_constraints(z, nx, nu, x0, xT, evader_speed_min, evader_speed_max, t_min, t_max), phase_1_options);

if exit_flag == -2
    disp('stopping from min time')
    return;
end
for trial= 1:size(points, 2)

    disp(trial);
    if isequal(points(:, trial), [0 0]')
        continue
    end
    %% Initial conditions:
    pursuer_pose_init = [points(:,trial); 0];
    
    % Boundary conditions
    nx = 3;
    nu = 2;
    
    x0 = evader_pose_init;
    xT = zeros(nx, 1);
    x0(3) = 0;
    xT(1) = 0;
    xT(2) = 0;
    
    infeasible_points = [];
    
    
    
    


    
  
    %% Optimization section
   
    
    u_vec = (xT(1:2) - x0(1:2)) / norm(xT(1:2) - x0(1:2));
    xT(3) = atan2(u_vec(2), u_vec(1));
    % xT(3) = -pi/2;
    
    
    z0 = zeros(nx * (N + 1) + nu * N + 1, 1);
    
    % Initial guess: linear interpolation
    for k = 0:N
        z0(nx*k + 1: nx*(k + 1)) = x0 + (k/N)*(xT-x0);
    end
    
    % Initialize all control inputs to a constant
    z0(nx*(k + 1) + 1:end - 1) = 0;
    
    % last entry in the decision variable is the scenario execution time
    z0(end) = t_max;
    
    %% Solve NLP
    

    
    [z_penalty, ~, exit_flag, ~] = fmincon(@(z) pursuer_cost(z, nx, nu, R_avoid, pursuer_pose_init, pursuer_speed_max, evader_speed_max), z_solo, [], [], [], [], [], [], @(z) dynamics_constraints(z, nx, nu, x0, xT, evader_speed_min, evader_speed_max, t_min, t_max), phase_1_options);
    flags(trial) = exit_flag;
    if exit_flag == -2
       disp('infeasiblelelelel')
       
    else
        [z, cost_val,exit_flag] = fmincon(@(z) min_time_cost(z, nx, nu), z_penalty, [], [], [], [], [], [], @(z) dynamics_avoid_pursuer_constraints(z, nx, nu, x0, xT, R_avoid, pursuer_pose_init, evader_speed_min, evader_speed_max, pursuer_speed_max, t_min, t_max), phase_2_options);

        q = toc;

        % Extract state and input trajectories
        [X, U, T] = unpack(z,nx,nu);

        %% Make plots
        % plot_pursuer_evader_forMC(X, U, T, 0.01, pursuer_pose_init, pursuer_speed_max,exit_flag);
        % title(['Collocation, cost = ' num2str(cost_val) ', time = ' num2str(t) '[s]'],FontSize=18)
    end
    
    pose(:,trial) = pursuer_pose_init(1:2);


end
plot_pursuer_evader_forMC(pose, flags,evader_pose_init);


%% Unpack named states from state vector
function [pos_x, pos_y, theta] = unpack_state(x)
pos_x = x(1);
pos_y = x(2);
theta = x(3);
end


%%  Dynamics constraints
% fmincon treats the nonlinear constraints as
%   cineq <= 0 (inequality constraints)
%   ceq = 0    (equality constraints)
function [cineq, ceq] = dynamics_constraints( ...
    z, nx, nu, x0, xT, speed_min, speed_max, t_min, t_max ...
    )
% z:    decision variables
% nx:   size of state variables
% nu:   size of input variable
% x0:   initial state
% xT:   desired final state
% R_avoid: radius of avoidance of stationary point
% c_avoid: position of stationary point to avoid (2x1)
% speed_min: evader's minimum speed
% speed_max: evader's maximum speed
% t_min: minimum execution time
% t_max: maximum execution time

[X, U, T] = unpack(z, nx, nu);

N = length(U);
dt = T/N;

ceq = [];
ceq = [ceq; X(:, 1) - x0; X(1:2, end) - xT(1:2)];

for k = 1:N
    k1 = dubins_dynamics(X(:, k), U(:, k));
    k2 = dubins_dynamics(X(:, k) + k1 * dt / 2, U(:, k));
    k3 = dubins_dynamics(X(:, k) + k2 * dt / 2, U(:, k));
    k4 = dubins_dynamics(X(:, k) + k3 * dt, U(:, k));

    ceq = [ceq; X(:, k + 1) - X(:, k) - (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4)];
end

% speed commands between [0,3] and angular speed commands between
% [-2pi/3, 2pi/3] (swag)

% stack control inequalities vertically, makes it easier to add more
% inequality constraints
cineq = [];
for k = 1:N
    cineq = [cineq; -U(1:2,k) + [speed_min, -3*pi]'; U(1:2,k) - [speed_max, 3*pi]'];
end

cineq = [cineq; T - t_max; t_min - T];
end


%% Pursuer avoidance and dynamics constraints
% fmincon treats the nonlinear constraints as
%   cineq <= 0 (inequality constraints)
%   ceq = 0    (equality constraints)
function [cineq, ceq] = dynamics_avoid_pursuer_constraints( ...
    z, nx, nu, x0, xT, R_avoid, pursuer_init, evader_speed_min, evader_speed_max, pursuer_speed_max, t_min, t_max  ...
    )
% z:    decision variables
% nx:   size of state variables
% nu:   size of input variable
% x0:   initial state
% xT:   desired final state
% R_avoid: radius of avoidance of stationary point
% pursuer_init: pursuer's initial pose (3x1)
% evader_speed_min: evader's minimum speed
% evader_speed_max: evader's maximum speed
% pursuer_speed_max: pursuer's maximum speed
% t_min: minimum execution time
% t_max: maximum execution time

[X, U, T] = unpack(z, nx, nu);

N = length(U);
dt = T/N;

ceq = [];
ceq = [ceq; X(:, 1) - x0; X(1:2, end) - xT(1:2)];

for k = 1:N
    k1 = dubins_dynamics(X(:, k), U(:, k));
    k2 = dubins_dynamics(X(:, k) + k1 * dt / 2, U(:, k));
    k3 = dubins_dynamics(X(:, k) + k2 * dt / 2, U(:, k));
    k4 = dubins_dynamics(X(:, k) + k3 * dt, U(:, k));

    ceq = [ceq; X(:, k + 1) - X(:, k) - (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4)];
end

% speed commands between [0,3] and angular speed commands between
% [-2pi/3, 2pi/3] (swag)
% cineq = [-U + [0, -3*pi]'; U - [18, 3*pi]'];
% stack control inequalities vertically, makes it easier to add more
% inequality constraints
cineq = [];
for k = 1:N
    cineq = [cineq; -U(1:2,k) + [evader_speed_min, -3*pi]'; U(1:2,k) - [evader_speed_max, 3*pi]'];
end

pursuer_pose = pursuer_init;
% avoid the pursuer
for k = 1:N
    pursuer_pose = updatePursuerPose(pursuer_pose, X(:, k), pursuer_speed_max, U(2,k), dt);
    cineq = [cineq; R_avoid^2 - dot(X(1:2,k) - pursuer_pose(1:2), X(1:2,k) - pursuer_pose(1:2))];
end

cineq = [cineq; T - t_max; t_min - T];
end

%% Pack named states into one state vector
function x = pack_states(pos_x, pos_y, theta)
x = zeros(3, 1);
x(1) = pos_x;
x(2) = pos_y;
x(3) = theta;
end

%% Unpack state and input from decision vector
function [X, U, T] = unpack(z, nx, nu)
% Horizon length
N = (length(z) - nx - 1) / (nx + nu); % Exclude final state
X = reshape(z(1: nx*(N + 1)), nx, N + 1);
U = reshape(z(nx * (N + 1) + 1:end - 1), nu, N);
T = z(end);
end

%% Minimum time cost function
function J = min_time_cost(z, nx, nu)
% z:    decision variables
% nx:   size of state variables
% nu:   size of input variable

[~, U, T] = unpack(z, nx, nu);
U_flat = reshape(U, 1, []);
N = length(U);
dt = T / N;

J = T + 0.005 * dt * sum(U_flat.^2);
end

%% Pursuer region avoidance cost function
function J = pursuer_cost(z, nx, nu, R_avoid, pursuer_init, pursuer_max_speed, evader_max_speed)
% pursuer_init - pursuer's initial pose [3x1]
% disp(nx);
% disp(nu);
[X, U, T] = unpack(z, nx, nu);

N = length(U);
dt = T / N;
pursuer_pose = pursuer_init;

avoid_cost = 0;
% avoidance cost per collocation point is a gaussian centered on
% c_avoid, with a stddev of R_avoid. the idea is to allow the penalty
% to taper off for large distances
for k = 1:N
    pursuer_pose = updatePursuerPose(pursuer_pose, X(:, k), pursuer_max_speed, U(2,k), dt);
    avoid_cost = avoid_cost + (1/sqrt(2*pi* R_avoid)*exp(- dot(X(1:2,k) - pursuer_pose(1:2), X(1:2,k) - pursuer_pose(1:2))/(2*R_avoid^2)));
end

J = avoid_cost;
end
