function [theta1, theta2, theta3] = orth_wrist_inv_kin(C)
    % Inverse kinematics for the orthogonal spherical wrist.
    % Returns 2 solutions (2x1 each), or 1 if singular (k_3 = +/-k_0).
    
    tolerance = 1e-9;
    k_0 = [0;0;1];
    j_0 = [0;1;0];
    j_3 = C(:,2);
    k_3 = C(:,3);
    
    % singular: joints 1 and 3 line up, so pick theta1 = 0
    if norm(cross(k_0, k_3)) < tolerance
        theta1 = 0;
        a = j_0;
        theta2 = kahanP2(a, k_0, k_3);
        theta3 = kahanP2(k_3, a, j_3);
        return;
    end
    
    % joint 2 axis is perpendicular to k_0 and k_3; +/- gives 2 solutions
    a_1 = (cross(k_0, k_3) / norm(cross(k_0, k_3)));
    a_2 = -a_1;
    theta1 = zeros(2,1);
    theta2 = zeros(2,1);
    theta3 = zeros(2,1);
    
    theta1(1) = kahanP2(k_0, j_0, a_1);   % j_0 -> a about k_0
    theta2(1) = kahanP2(a_1, k_0, k_3);   % k_0 -> k_3 about a
    theta3(1) = kahanP2(k_3, a_1, j_3);   % a -> j_3 about k_3
    
    theta1(2) = kahanP2(k_0, j_0, a_2);
    theta2(2) = kahanP2(a_2, k_0, k_3);
    theta3(2) = kahanP2(k_3, a_2, j_3);
end