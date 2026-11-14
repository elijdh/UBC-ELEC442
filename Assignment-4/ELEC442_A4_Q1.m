% ELEC 442 Assignment 4, Q1
% Student Name: Elijah Chang

clear; clc; close all;
format short g;

diary off
if exist('elec442_a4_q1_diary.txt', 'file'), delete('elec442_a4_q1_diary.txt'); end
diary('elec442_a4_q1_diary.txt')

% test cases: {od, kd, jd}
% A: assignment hint, should give the max 12 sets
% B: pose from p560forkin at A2's qC = [45 -45 45 0 -30 90], so one
%    solution should come back as qC (8 sets)
% C: pose from q = [90 -60 -100 30 60 0], low and to the side, where the
%    joint limits remove most sets (3 sets)
tests = {{[317;506;673], [0.769;0.401;0.498], [-0.389;-0.325;0.862]}, ...
    {[74.9;285.8;790.4], [-0.354;-0.354;0.866], [0.612;0.612;0.5]}, ...
    {[-175.1;554.8;57.4], [-0.433;-0.099;-0.896], [0.866;-0.321;-0.383]}};
names = {'A (assignment hint)', 'B (from A2 qC)', 'C (near joint limits)'};

for k = 1:3
    od = tests{k}{1}; kd = tests{k}{2}; jd = tests{k}{3};
    kdn = kd/norm(kd);

    Q = p560invkin(od, kd, jd);

    fprintf('\n===== Case %s =====\n', names{k});
    fprintf('od = [%s] mm, kd = [%s], jd = [%s]\n', num2str(od'), num2str(kd'), num2str(jd'));
    fprintf('%d valid solution(s):\n', size(Q,1));
    disp(Q);

    % verify each solution with forward kinematics from Assgt #2
    for n = 1:size(Q,1)
        T = p560forkin(Q(n,:)');
        fprintf('set %2d: |o6 - od| = %.2e mm, |k6 - kd| = %.2e\n', ...
            n, norm(T(1:3,4) - od), norm(T(1:3,3) - kdn));
    end
end

diary off