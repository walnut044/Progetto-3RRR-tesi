function [phy] = guess(pos, armLenght)
%GUESSES generates the angle values for active and passive joints of the
%mechanism starting from the initial position (x, y and rotation coordinates of the
%end effector)

%position of base joints and platform joints
baseJoints =    [0 0;...
    0.8 0;...
    0.4 0.894]; %m

a = acosd(0.1/0.1667);

platJoints =    [pos(1)+0.1667*cosd(180+a+pos(3)) pos(2)+0.1667*sind(180+a+pos(3));...
    pos(1)+0.1667*cosd(pos(3)-a) pos(2)+0.1667*sind(pos(3)-a);...
    pos(1)+0.1667*cosd(pos(3)+90) pos(2)+0.1667*sind(pos(3)+90)];    %m

legVectors =    platJoints - baseJoints;
legAng =        atan2d(legVectors(:,2), legVectors(:,1));
legMod =        vecnorm(legVectors.').';

%calculating joint angles
gamma =     acosd(legMod/(2*armLenght));

phy =   [legAng(1)-gamma(1) legAng(2)-gamma(2) legAng(3)-gamma(3)...
    2*gamma(1) 2*gamma(2) 2*gamma(3)...
    -gamma(1)-legAng(1)+pos(3) -gamma(2)-legAng(2)+pos(3) -gamma(3)-legAng(3)+pos(3)];


end