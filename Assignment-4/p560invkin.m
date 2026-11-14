function Q=p560invkin(od,kd,jd)
% Student Name: Elijah Chang
%
% Accepts the desired end-effector position od (3x1, in mm), approach
% vector kd (3x1) and sliding vector jd (3x1) of a Puma 560 robot, all
% w.r.t. the base frame, and, thru closed-form inverse kinematics,
% computes all valid joint vectors. Each row of Q is one solution
% [q1 q2 q3 q4 q5 q6] (in degrees).
%
% Eq (#) numbers refer to my derivation notes.
% Uses kahanP2, kahanP3, kahanP4 (Assgt #3) and DH_homog (Assgt #2).

% D-H values (same as p560forkin)
d=[0 0 -149.1 433.1 0 60];
a=[0 431.8 20.3 0 0 0];
alpha=[-pi/2 pi pi/2 pi/2 -pi/2 0];

% joint limits in degrees, row i = joint i
lims=[-160 160; -225 45; -135 135; -110 170; -100 100; -266 266];

k0=[0;0;1]; % base frame z axis
j0=[0;1;0]; % base frame y axis

% make kd, jd unit length and orthogonal
kd=kd/norm(kd);
jd=jd-dot(jd,kd)*kd;
jd=jd/norm(jd);

% Eq (1): wrist centre
o4=od-d(6)*kd;

% Eq (3)-(4): sides of the elbow triangle
r=sqrt(norm(o4)^2-d(3)^2);   % in-plane shoulder to wrist distance
c=sqrt(a(3)^2+d(4)^2);       % straight-line forearm length

% Eq (5)-(7): theta3, elbow up and elbow down
phi=kahanP4(a(2),c,r);
gam=atan2(a(3),d(4));
if isnan(phi)
    Q=[];                    % out of reach
    return;
end
theta3_list=[phi-gam, -phi-gam];

Q=[];
for t3=theta3_list,
    % Eq (8): wrist position with t1 = t2 = 0
    v=[a(2)+d(4)*cos(t3)-a(3)*sin(t3);
        -d(3);
        d(4)*sin(t3)+a(3)*cos(t3)];

    % Eq (9)-(10): Kahan P3 on e^(-t1 k0x) o4 = e^(t2 j0x) v (2 solutions)
    [negt1,t2_list]=kahanP3(k0,j0,o4/norm(o4),v/norm(v));

    for m=1:2,
        t1=-negt1(m);
        t2=t2_list(m);

        % Eq (11): wrist base frame C3 from the first 3 links
        H3=DH_homog(a(1),alpha(1),d(1),t1)* ...
            DH_homog(a(2),alpha(2),d(2),t2)* ...
            DH_homog(a(3),alpha(3),d(3),t3+pi/2);
        j3=H3(1:3,2);
        k3=H3(1:3,3);

        for sg=[1 -1],
            % Eq (12): k4, two wrist solutions
            k4=sg*cross(k3,kd)/norm(cross(k3,kd));

            % Eq (13): Kahan P2 three times
            t4=kahanP2(k3,-j3,k4);   % e^(t4 k3x)(-j3) = k4
            t5=kahanP2(k4,k3,kd);    % e^(t5 k4x) k3   = k6
            t6=kahanP2(kd,-k4,jd);   % e^(t6 k6x)(-k4) = j6

            q=[t1 t2 t3 t4 t5 t6]*180/pi;
            if any(isnan(q)), continue; end

            % Eq (14): joint 2 range passes -180, so also try q2-360
            if q(2)>lims(2,2), q(2)=q(2)-360; end

            % Eq (14): joint 6 covers more than 360, so try q6 +/- 360 too
            for q6=q(6)+[-360 0 360],
                qn=[q(1:5) q6];
                if all(qn'>=lims(:,1) & qn'<=lims(:,2))
                    Q=[Q; qn];
                end
            end
        end
    end
end