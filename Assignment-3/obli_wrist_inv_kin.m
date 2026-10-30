function [theta1, theta2, theta3] = obli_wrist_inv_kin(C, psi)
    % Inverse kinematics for the oblique spherical wrist with tilt psi.
    % Returns 2 solutions (2x1 each), 1 if singular, or NaN if out of reach.
    
    tolerance = 1e-9;
    k_0 = [0;0;1];
    i_0 = [1;0;0];
    k_3 = C(:,3);
    a_0 = [0; -sin(psi); cos(psi)];   % joint 2 axis at home (tilted by psi)
    v = C * a_0;                      % same tilted axis, attached to frame 3
    
    if norm(cross(k_0, k_3)) < tolerance
        if dot(k_0, k_3) > 0
            % straight up: theta2 = 0, joints 1 and 3 line up -> pick theta1 = 0
            theta1 = 0;
            theta2 = 0;
            theta3 = kahanP2(k_0, i_0, C(:,1));
            return;
        else
            % straight down: can't reach with psi < 90 deg
            theta1 = NaN; theta2 = NaN; theta3 = NaN;
            return;
        end
    end
    
    % joint 2's axis = a_0 rotated by theta1 about k_0
    %                = v rotated by -theta3 about k_3  -> Kahan P3
    [theta1, phi] = kahanP3(k_0, k_3, a_0, v);
    theta3 = -phi;
    
    theta2 = zeros(2,1);
    for i = 1:2
        % rotate a_0 about z by theta1 to get joint 2's actual axis
        Rz = [cos(theta1(i)) -sin(theta1(i)) 0;
            sin(theta1(i))  cos(theta1(i)) 0;
            0               0              1];
        w = Rz * a_0;
        theta2(i) = kahanP2(w, k_0, k_3);   % k_0 -> k_3 about w
    end
end