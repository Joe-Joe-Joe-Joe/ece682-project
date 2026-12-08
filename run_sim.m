params = [0.547, 0.0033, 0.0033, 0.0058, 9.81]; % numerical params from Dong et al
m = params(1);
g = params(5);
wind = zeros(6,1);
rng(0);

data = load("F.mat");
F = data.F;
observer = data.observer;

%initial conditions
% dynamics are 12 states
x_0 = [0.5 1 1 ...
    0 -0.01 0 ...
    0 0 0 ...
    -0.001 0 0]; % slight curve

if observer.tracking_flag == 1 %output regulation controller
    x_0 = x_0*0; 
    x_0(1:2) = [1,0]; %behaves badly if this isnt the initial condition
    ex_0 = zeros(1,7);
    xc_0 = zeros(1,26);
    x0 = [x_0 ex_0 xc_0];

    x0(13) = 1; %r_x
    x0(16) = 6.25/10; %rdot_y
elseif observer.tracking_flag == 2 %H2 control
    % H2 controller has 12 states
    xc_0 = zeros(1,12);
    x0 = [x_0 xc_0];
else % min order obs controller
% min obs is 3 states
z_0 = [0 0 0]; 
x0 = [x_0 z_0];
end

u_eq = [m*g 0 0 0]';
f = @(t,x) (quad_dynamics_inertial(t,x,u_eq,generate_wind(t),params,F,observer));

tend = 10; % SET THE RUNTIME HERE; dont recommend running H2 for more than 10s
opts = odeset('Stats','on');
[t,y] = ode45(f,[0, tend],x0,opts);

%% Visualize data
close all;
visualize(t,y,observer.tracking_flag)

%% local function
function [wind] = generate_wind(t)
    if (22 < t) && (t < 23)
        wind = [0.3 0 0 0 0 0]';
    elseif (25 < t) && (t < 26)
        wind = [0 0.2 0 0 0 0]';
    else
        wind = zeros(6,1);
    end
end