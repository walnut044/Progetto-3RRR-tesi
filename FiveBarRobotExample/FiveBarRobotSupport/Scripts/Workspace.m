% Define centre coordinates and radius of the desired workspace
coord_x = 0.4;      % m
coord_y = 0.35;     % m
radius = 0.15;      % m

% Definition of axis position [x y]
coordA1 = [0 0];        % m
coordA2 = [0.8 0];      % m
coordA3 = [0.4 0.894];  % m

%% Calculating minimum arm lengths (same length for every arm)
A1 = sqrt((coordA1(1)-coord_x)^2 + (coordA1(2)-coord_y)^2);
A2 = sqrt((coordA2(1)-coord_x)^2 + (coordA2(2)-coord_y)^2);
A3 = sqrt((coordA3(1)-coord_x)^2 + (coordA3(2)-coord_y)^2);

% Minimum theoretical arm length required
arm_min = (max([A1 A2 A3]) + radius + 0.1667) / 2;

% Rounding with safety margin (e.g., round up to nearest 0.05 m)
margin = 0.02; % 2 cm safety margin
arm = ceil((arm_min + margin) / 0.05) * 0.05; % Result: 0.45 m if arm_min ~ 0.42 m

%% Calculating orientation angles phy (accounting for inverted y-axis)
% When y-axis is inverted, dy_virtual = -(coordA_y - coord_y) = (coord_y - coordA_y)
dy1 = coord_y - coordA1(2);
dx1 = coord_x - coordA1(1);
phyA1 = atan2(dy1, dx1);

dy2 = coord_y - coordA2(2);
dx2 = coord_x - coordA2(1);
phyA2 = atan2(dy2, dx2);

dy3 = coord_y - coordA3(2);
dx3 = coord_x - coordA3(1);
phyA3 = atan2(dy3, dx3);

%% Calculating maximum actuated joint angle
cGamma1M = ((radius + 0.1667 + arm)^2 - A1^2 - arm^2) / (-2*A1*arm);
Gamma1M = acos(cGamma1M);               % rad
Phy1M = (phyA1 - Gamma1M) * 180 / pi;    % deg

cGamma2M = ((radius + 0.1667 + arm)^2 - A2^2 - arm^2) / (-2*A2*arm);
Gamma2M = acos(cGamma2M);               % rad
Phy2M = (phyA2 - Gamma2M) * 180 / pi;    % deg

cGamma3M = ((radius + 0.1667 + arm)^2 - A3^2 - arm^2) / (-2*A3*arm);
Gamma3M = acos(cGamma3M);               % rad
Phy3M = (phyA3 - Gamma3M) * 180 / pi;    % deg

%% Calculating minimum actuated joint angle
cGamma1m = ((arm - radius - 0.1667)^2 - A1^2 - arm^2) / (-2*A1*arm);
Gamma1m = acos(cGamma1m);               % rad
Phy1m = (phyA1 - Gamma1m) * 180 / pi;    % deg

cGamma2m = ((arm - radius - 0.1667)^2 - A2^2 - arm^2) / (-2*A2*arm);
Gamma2m = acos(cGamma2m);               % rad
Phy2m = (phyA2 - Gamma2m) * 180 / pi;    % deg

cGamma3m = ((arm - radius - 0.1667)^2 - A3^2 - arm^2) / (-2*A3*arm);
Gamma3m = acos(cGamma3m);               % rad
Phy3m = (phyA3 - Gamma3m) * 180 / pi;    % deg