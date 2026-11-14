% ELEC 442 Assignment 4, Q2
% Student Name: Elijah Chang

clear; clc; close all;
format short g;

diary off
if exist('elec442_a4_q2_diary.txt', 'file'), delete('elec442_a4_q2_diary.txt'); end
diary('elec442_a4_q2_diary.txt')

% starting configuration qc from Assgt #2 (nonsingular, mu1 = 0.384)
qc = [45 -45 45 0 -30 90]';

% same desired poses as Q1: {od, kd, jd}
tests = {{[317;506;673], [0.769;0.401;0.498], [-0.389;-0.325;0.862]}, ...
    {[74.9;285.8;790.4], [-0.354;-0.354;0.866], [0.612;0.612;0.5]}, ...
    {[-175.1;554.8;57.4], [-0.433;-0.099;-0.896], [0.866;-0.321;-0.383]}};
names = {'A', 'B', 'C'};

for k = 1:3
    od = tests{k}{1}; kd = tests{k}{2}; jd = tests{k}{3};

    [q, iter] = p560newton(od, kd, jd, qc);

    fprintf('\n===== Case %s =====\n', names{k});
    fprintf('iterations: %d\n', iter);
    fprintf('q = [%s] deg\n', num2str(q', '%9.3f'));

    % check with forward kinematics
    T = p560forkin(q);
    fprintf('|o6 - od| = %.2e mm, |k6 - kd| = %.2e\n', ...
        norm(T(1:3,4) - od), norm(T(1:3,3) - kd/norm(kd)));
end

diary off