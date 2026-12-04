%% Dubins dynamical system
%% x_dot = f(x, u)
%% returns x_dot given x (state) and u (control input)
function x_dot = dubins_dynamics(x, u)
    theta = x(3);
    x_dot = [u(1) * cos(theta), u(1) * sin(theta), u(2)]';
end
