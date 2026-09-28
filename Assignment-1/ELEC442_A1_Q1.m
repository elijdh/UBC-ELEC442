%% ELEC 442 Assignment 1, Q1e:
% Elijah Chang

clear;
clc;

%% Setup: the given transform
Q1 = [-1/2, -sqrt(3)/2, 0;  % given rotation about z
    sqrt(3)/2, -1/2, 0;
    0, 0, 1];
Q2 = [1, 0, 0;              % given rotation about x
    0, 1/sqrt(2), 1/sqrt(2);
    0, -1/sqrt(2), 1/sqrt(2)];

Q = Q1*Q2;                  % full rotation (z first, then x)
d = [-2; 2*sqrt(3); 3];     % frame 1 origin in frame 0 (cm)

T = [Q, d; 0 0 0 1]         % 0T1

%% Q1a:
% see submitted homework, page 1
theta_1 = 120;             % my answer for theta_1, in deg
d_1    = 3;               % my d_1 in cm
a_1     = 4;               % my a_1 in cm
alpha_1 = -45;             % my alpha_1, in deg

Rz = [cosd(theta_1), -sind(theta_1), 0;
    sind(theta_1),  cosd(theta_1), 0;
    0, 0, 1];
Rx = [1, 0, 0;
    0, cosd(alpha_1), -sind(alpha_1);
    0, sind(alpha_1),  cosd(alpha_1)];

T_DH = [Rz*Rx, [a_1*cosd(theta_1); a_1*sind(theta_1); d_1];  % DH rotation + DH offset column
    0 0 0 1]

diff_a = norm(T_DH - T)  % norm = size of the difference; ~0 means my DH values rebuild T

theta_check = atan2d(Q1(2,1), Q1(1,1))  % Q1(2,1) = row 2, col 1 = sin; atan2d keeps quadrant
alpha_check = atan2d(Q2(3,2), Q2(2,2))  % sin sits at (3,2) in Rx, cos at (2,2)

%% Q1b:
% see submitted homework, page 1
p1 = [1; 0; 0];                     % the point as given in frame 1 (cm)
p0_T = T*[p1; 1]                    % stacking a 1 underneath lets the 4x4 add the offset d
p0_hand = [-5/2; (5*sqrt(3))/2; 3]    % what I got by hand
diff_b = norm(p0_T(1:3) - p0_hand)  % compare my answer to calculated

%% Q1c:
% see submitted homework, page 1
p0c = [1; 0; 0];                    % a new point, in frame 0 (cm)
p1_T = T \ [p0c; 1]                 % backslash solves T*x = b, i.e. applies T's inverse
p1_hand = [-9/2; ((6*sqrt(2)) - sqrt(6))/4; -((6*sqrt(2)) + sqrt(6))/4]  % my answer
diff_c = norm(p1_T(1:3) - p1_hand)  % compare my answer to calculated

%% Q1d: 
% see submitted homework, page 2
w0 = [1; 0; 0];                     % angular velocity in frame 0 (rad/s)
w1 = Q' * w0                        % apostrophe = transpose; no d because it's a direction
w1_hand = [-1/2; -sqrt(6)/4; -sqrt(6)/4]  % my answer
diff_d = norm(w1 - w1_hand)         % compare my answer to calculated


