function [phy] = guess(position, armLenght)
%GUESSES generates the angle values for active and passive joints of the
%mechanism starting from the initial position (x and y coordinates of the
%end effector

%position of base joints and platform joints
baseJoints =    [0 0;...
                0.8 0;...
                0.4 0.894]; %m

platJoints =    [position(1)-0.1 position(2)-0.1333;...
                position(1)+0.1 position(2)-0.1333;...
                position(1) position(2)+0.1667];    %m

legVectors = platJoints - baseJoints;
legAng = atan2d(legVectors(:,2), legVectors(:,1));
legMod = vecnorm(legVectors.').';

%calculating joint angles
gamma = acosd(legMod/(2*armLenght));

phy =   [ceil(legAng(1)-gamma(1)) ceil(legAng(2)-gamma(2)) ceil(legAng(3)-gamma(3))...
        ceil(2*gamma(1)) ceil(2*gamma(2)) ceil(2*gamma(3))...
        ceil(-gamma(1)-legAng(1)) ceil(-gamma(2)-legAng(2)) ceil(-gamma(3)-legAng(3))];


end