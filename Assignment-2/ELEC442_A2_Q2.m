% ELEC 442 Assignment 2, Q2(c)-(e)
% Student Name: Elijah Chang

clear; clc; close all;
format short g;

clean = @(M) M .* (abs(M) > 1e-9);

diary('elec442_a2_q2_diary.txt')

qs    = {[0 0 0 0 0 0]', ...
    [0 0 -90 0 0 180]', ...
    [45 -45 45 0 -30 90]'};
names = {'qA', 'qB', 'qC'};

for k = 1:3
    q = qs{k};

    % Q2c
    [T, J, O] = p560forkin(q);

    fprintf('\n===== %s = [%s] deg =====\n', names{k}, num2str(q'));
    disp('T ='); disp(clean(T));
    disp('J ='); disp(clean(J));

    % Q2d 
    s = svd(J);

    mu1 = min(s);

    mu2 = min(s) / max(s);

    mu3 = prod(s);

    fprintf('Metric 1 (min singular value)      mu1 = %g\n', mu1);
    fprintf('Metric 2 (inverse condition number) mu2 = %g\n', mu2);
    fprintf('Metric 3 (ellipsoid volume)         mu3 = %g\n', mu3);

    % Q2e:
    figure;
    plot3(O(1,:), O(2,:), O(3,:), '-*', 'LineWidth', 1.5, 'MarkerSize', 10);
    hold on;
    lbl = {'o_0,o_1', '', 'o_2', 'o_3', 'o_4,o_5', '', 'o_6'};
    for i = 1:7
        text(O(1,i), O(2,i), O(3,i), ['  ' lbl{i}]);
    end
    grid on; axis equal;
    xlabel('x_0 (mm)'); ylabel('y_0 (mm)'); zlabel('z_0 (mm)');
    title(sprintf('Puma 560 link origins, %s', names{k}));
    view(3);
end

diary off