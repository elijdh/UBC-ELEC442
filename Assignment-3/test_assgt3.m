% Test script for ELEC442 Assignment 3
% Runs every function on test cases with known answers and saves the
% session (commands + output) to assgt3_session.txt

diary('assgt3_session.txt');
echo on

% ---------------- kahanP1 ----------------
kahanP1([1;0;0], [0;1;0])        % expect pi/2
kahanP1([1;0;0], [-1;0;0])       % expect pi
kahanP1([0;0;0], [1;0;0])        % expect NaN (zero vector)

% ---------------- kahanP2 ----------------
kahanP2([0;0;1], [1;0;0], [0;1;0])   % expect pi/2
kahanP2([0;0;1], [0;1;0], [1;0;0])   % expect -pi/2
kahanP2([0;0;1], [0;0;1], [0;0;1])   % expect NaN (u on axis)
kahanP2([0;0;1], [1;0;0], [0;2;0])   % expect NaN (different lengths)

% ---------------- kahanP3 ----------------
[theta, phi] = kahanP3([0;0;1], [1;0;0], [1;0;0], [0;0;1])   % expect +/-pi/2 pairs
[theta, phi] = kahanP3([0;0;1], [1;0;0], [0;0;1], [1;0;0])   % expect NaN (no common w)

% ---------------- kahanP4 ----------------
kahanP4(3, 4, 5)   % expect pi/2 (right triangle)
kahanP4(1, 1, 2)   % expect 0 (flat)
kahanP4(1, 1, 0)   % expect pi (folded back)
kahanP4(1, 1, 3)   % expect NaN (not a triangle)

% helper: rotation matrix exp(th * k x)
rot = @(k, th) expm(th * [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0]);
k = [0;0;1];  j = [0;1;0];  i = [1;0;0];

% ---------------- orthogonal wrist ----------------
% build C from known angles, check they come back
C = rot(k, 0.3) * rot(j, 0.5) * rot(k, -0.7);
[t1, t2, t3] = orth_wrist_inv_kin(C)   % expect (0.3, 0.5, -0.7) and (0.3-pi, -0.5, -0.7+pi)

% singular: theta2 = 0, only theta1 + theta3 matters
C = rot(k, 0.4) * rot(j, 0) * rot(k, 0.2);
[t1, t2, t3] = orth_wrist_inv_kin(C)   % expect (0, 0, 0.6)

% ---------------- oblique wrist ----------------
psi = 0.6;
build = @(t1,t2,t3) rot(k,t1)*rot(i,psi)*rot(k,t2)*rot(i,-psi)*rot(k,t3);

C = build(0.3, 0.5, -0.7);
[t1, t2, t3] = obli_wrist_inv_kin(C, psi)   % expect (0.3, 0.5, -0.7) in one row
err1 = norm(build(t1(1), t2(1), t3(1)) - C)  % both rows should rebuild C (~1e-15)
err2 = norm(build(t1(2), t2(2), t3(2)) - C)

% singular: theta2 = 0 -> expect (0, 0, 0.6)
[t1, t2, t3] = obli_wrist_inv_kin(build(0.4, 0, 0.2), psi)

% out of reach: tilt of 1.5 rad > 2*psi = 1.2 -> expect NaN
[t1, t2, t3] = obli_wrist_inv_kin(rot(i, 1.5), psi)

echo off
diary off