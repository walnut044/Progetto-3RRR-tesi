function [phy] = workspace(centre_x, centre_y, radius)
%WORKSPACE gives you the minimum and maximum angle of the actuated joints
%based on the data of the desired working area

%Position of actuated joints
baseJoints =    [0 0;...
                0.8 0;...
                0.4 0.894];      % m

vectors = [centre_x-baseJoints(:,1) centre_y-baseJoints(:,2)];
vecAngles = atan2d(vectors(:,2), vectors(:,1));
vecLenght = vecnorm(vectors.').';

% Minimum theoretical arm length required
arm_min = (max(vecLenght) + radius + 0.1667) / 2;

% Rounding with safety margin (e.g., round up to nearest 0.05 m)
margin = 0.01; % 2 cm safety margin
arm = ceil((arm_min + margin) / 0.05) * 0.05; % Result: 0.45 m if arm_min ~ 0.42 m

%calulating minimum angles
gammaMin = acosd(((arm+0.1667+radius)^2 - vecLenght.^2 - arm^2)/...
        (-2*arm*vecLenght));

phyMin = (vecAngles-gammaMin(:,3));

%calulating maximum angles
gammaMax = acosd(((arm-0.1667-radius)^2 - vecLenght.^2 - arm^2)/...
        (-2*arm*vecLenght));

phyMax = (vecAngles-gammaMax(:,3));

phy = [phyMin.' phyMax.'];
end