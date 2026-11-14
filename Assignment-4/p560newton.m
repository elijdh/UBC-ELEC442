function [q,iter]=p560newton(od,kd,jd,q0)
% Student Name: Elijah Chang
%
% Accepts the desired end-effector position od (3x1, in mm), approach
% vector kd (3x1) and sliding vector jd (3x1) of a Puma 560 robot, all
% w.r.t. the base frame, plus a starting joint vector q0 (6x1, degrees),
% and, thru the iterative Newton method of Slide 4.19 / notes eq (5),
% computes a joint vector q (6x1, degrees) that reaches that pose.
% iter is the number of iterations used (-1 if it didn't converge).
%
% Uses p560forkin (Assgt #2) for o6, C6 and the Jacobian J.

tol=1e-6;     % stop when the pose error is this small
maxIter=100;  % give up after this many tries

% make kd, jd unit length and orthogonal, then build desired frame Cd
kd=kd/norm(kd);
jd=jd-dot(jd,kd)*kd;
jd=jd/norm(jd);
Cd=[cross(jd,kd) jd kd];

q=q0;
for iter=0:maxIter,
    [T,J]=p560forkin(q);
    o6=T(1:3,4);
    C6=T(1:3,1:3);

    % orientation error: rotation R takes C6 to Cd (Cd = R*C6),
    % written as angle th about axis s (both in base frame)
    R=Cd*C6';
    th=acos(max(min((trace(R)-1)/2,1),-1));
    w=[R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];  % = 2 sin(th) s
    if th<1e-9
        ths=w/2;                 % tiny angle: sin(th) ~ th
    else
        ths=th/(2*sin(th))*w;    % th*s
    end

    % pose error [od - o6; th*s]
    err=[od-o6; ths];
    if norm(err)<tol
        return;
    end

    % Newton update, pseudoinverse instead of inverse (J works in radians)
    q=q+pinv(J)*err*180/pi;
end

iter=-1; % didn't converge