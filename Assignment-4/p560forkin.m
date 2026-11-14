function [T,J,O]=p560forkin(q)
% Search for <???> to find sections to edit

% Student Name(s): Elijah Chang
% 
% Accepts input 6x1 joint vector q (in degrees) of a Puma 560 robot and,
% thru forward kinematics, computes the homogenous transformation matrix
% (T) relating the base and end-effector frames as well as the Jacobian
% matrix (J) relating end-effector pose velocity to joint velocities.

n=6; % # of degrees of freedom

% D-H values in "home" position
theta0=[0 0 pi/2 0 0 0];
d=[0 0 -149.1 433.1 0 60];
a=[0 431.8 20.3 0 0 0];
alpha=[-pi/2 pi pi/2 pi/2 -pi/2 0];

theta=theta0+q'*pi/180; % D-H theta angles (in radians)

k_vecs=[0;0;1]; % Seed for generating [k0 | k1 | ... | k5]
o_vecs=[0;0;0]; % Seed for generating [o0 | o1 | ... | o5]
H(:,:,1)=DH_homog(a(1),alpha(1),d(1),theta(1));

for i=2:n,
    k_vecs=[k_vecs,H(1:3,3,i-1)];
    o_vecs=[o_vecs,H(1:3,4,i-1)];
    H(:,:,i)=H(:,:,i-1)*DH_homog(a(i),alpha(i),d(i),theta(i));
end

T=H(:,:,6);
O = [o_vecs, T(1:3,4)];

% Consider including a line to compute [o6-o0 | o6-o1 | ... | o6-o5]; this
% can conveniently be done with one line of code using "repmat"

o6 = T(1:3,4);
J = zeros(6,6);
for i = 1:6
    J(1:3,i) = cross(k_vecs(:,i), o6 - o_vecs(:,i));
    J(4:6,i) = k_vecs(:,i);
end

