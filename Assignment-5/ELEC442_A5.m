% ELEC 442 Assignment 5
% Student Name: Elijah Chang
% runs the Simulink models (A5_1a, A5_1b, A5_2a, A5_2b) and saves the plots as .fig

clear; clc; close all;
format short g;

m1 = 1; m2 = 1; l1 = 1; l2 = 1; g = 9.81;    % same as the RR Robot block

%% Q1: open loop, (a) no friction, (b) friction tau = -0.5*qdot
for s = ['a' 'b']
    out = sim(['A5_1' s], 'ReturnWorkspaceOutputs', 'on');
    t = out.state_x.Time;
    X = squeeze(out.state_x.Data);
    if size(X,1) ~= numel(t), X = X'; end    % one row per time step
    q1 = X(:,1); q2 = X(:,2); w1 = X(:,3); w2 = X(:,4);

    % KE = 1/2 qdot' D qdot, using the D matrix from the robot block
    D11 = (m1+m2)*l1^2 + m2*l2^2 + 2*m2*l1*l2*cos(q2);
    D12 = m2*l2*(l2 + l1*cos(q2));
    D22 = m2*l2^2;
    KE = 0.5*(D11.*w1.^2 + 2*D12.*w1.*w2 + D22.*w2.^2);
    % PE = m*g*height of each mass (gravity along -j0)
    PE = (m1+m2)*g*l1*sin(q1) + m2*g*l2*sin(q1+q2);
    E = KE + PE;

    f = figure('Name', ['Q1' s]);
    subplot(3,1,1); plot(t, X(:,1:2)); grid on;
    ylabel('angle (rad)'); legend('\theta_1', '\theta_2'); title(['Q1(' s ')']);
    subplot(3,1,2); plot(t, X(:,3:4)); grid on;
    ylabel('velocity (rad/s)'); legend('\theta_1 dot', '\theta_2 dot');
    subplot(3,1,3); plot(t, KE, t, PE, t, E); grid on;
    ylabel('energy (J)'); xlabel('t (s)'); legend('KE', 'PE', 'total');
    savefig(f, ['Q1' s '.fig']);

    fprintf('Q1(%s): total energy %.4f J at t = 0, %.4f J at t = 30 s\n', s, E(1), E(end));
end

%% Q2a: PD + gravity, qd = [0; pi/2]
out = sim('A5_2a', 'ReturnWorkspaceOutputs', 'on');
t = out.state_x.Time;
X = squeeze(out.state_x.Data);
if size(X,1) ~= numel(t), X = X'; end
tt = out.tau.Time;
tau = squeeze(out.tau.Data);
if size(tau,1) ~= numel(tt), tau = tau'; end

f = figure('Name', 'Q2a');
subplot(2,1,1); plot(t, X(:,1:2)); hold on;
yline(0, '--'); yline(pi/2, '--'); grid on;    % set points
ylabel('angle (rad)'); legend('\theta_1', '\theta_2'); title('Q2(a) PD + gravity');
subplot(2,1,2); plot(tt, tau); grid on;
ylabel('torque (N m)'); xlabel('t (s)'); legend('\tau_1', '\tau_2');
savefig(f, 'Q2a.fig');

fprintf('Q2(a): q at 15 s = [%.4f, %.4f], qd = [0, %.4f]\n', X(end,1), X(end,2), pi/2);

%% Q2b: stiffness control, same model with 3 different Kp
gains = {'diag([1 1])', 'diag([0.2 1])', 'diag([1 0.2])'};
p0 = [0; -2];          % start position (m)
pd = p0 + [1; 1];      % set point (m)

load_system('A5_2b');
for k = 1:3
    set_param('A5_2b/Kp', 'Value', gains{k});    % swap the gain for this run
    out = sim('A5_2b', 'ReturnWorkspaceOutputs', 'on');
    tp = out.p.Time;
    P = squeeze(out.p.Data);
    if size(P,1) ~= numel(tp), P = P'; end
    tt = out.tau.Time;
    tau = squeeze(out.tau.Data);
    if size(tau,1) ~= numel(tt), tau = tau'; end

    f = figure('Name', sprintf('Q2b_Kp%d', k));
    subplot(2,2,[1 3]); plot(P(:,1), P(:,2)); hold on;
    plot(p0(1), p0(2), 'ko'); plot(pd(1), pd(2), 'rx');
    axis equal; grid on; xlabel('x (m)'); ylabel('y (m)');
    legend('path', 'start', 'target'); title(sprintf('Q2(b) Kp%d = %s', k, gains{k}));
    subplot(2,2,2); plot(tp, P); hold on;
    yline(pd(1), '--'); yline(pd(2), '--'); grid on;
    ylabel('position (m)'); legend('x', 'y');
    subplot(2,2,4); plot(tt, tau); grid on;
    ylabel('torque (N m)'); xlabel('t (s)'); legend('\tau_1', '\tau_2');
    savefig(f, sprintf('Q2b_Kp%d.fig', k));

    fprintf('Q2(b) Kp%d: p at 15 s = [%.4f, %.4f], pd = [%.1f, %.1f]\n', ...
        k, P(end,1), P(end,2), pd(1), pd(2));
end
close_system('A5_2b', 0);    % don't save the changed Kp
