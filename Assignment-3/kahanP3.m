function [theta, phi] = kahanP3(s_hat, t_hat, u, v)
    % Finds theta, phi so that u rotated about s_hat and v rotated about t_hat
    % land on the same vector w. Returns 2 solutions (2x1), or NaNs if none.
    
    tolerance = 1e-9;
    
    % parallel axes break the method, and rotation can't change length
    if norm(cross(s_hat, t_hat)) < tolerance || abs(norm(u) - norm(v)) > tolerance
        theta = [NaN; NaN];
        phi = [NaN; NaN];
        return;
    end
    
    % w = z + gamma*(s x t)/|s x t|, with z = alpha*s + beta*t
    c = dot(s_hat, t_hat);
    n = norm(cross(s_hat, t_hat))^2;
    alpha = (dot(u, s_hat) - c*dot(v, t_hat))/n;
    beta = (dot(v, t_hat) - c*dot(u, s_hat))/n;
    z = alpha*s_hat + beta*t_hat;
    
    % w has to be the same length as u
    gamma2 = norm(u)^2 - norm(z)^2;
    if gamma2 < -tolerance
        % no common w
        theta = [NaN; NaN];
        phi = [NaN; NaN];
        return;
    elseif gamma2 < 0
        % rounding error, solutions merge into one
        gamma2 = 0;
    end
    
    % the two possible w's
    gamma = sqrt(gamma2);
    s_x_t = cross(s_hat,t_hat);
    s_x_t_norm = norm(s_x_t);
    w_1 = z + gamma * (s_x_t / s_x_t_norm);
    w_2 = z - gamma * (s_x_t / s_x_t_norm);
    
    % use P2 to get each angle for each w
    theta = zeros(2,1); phi = zeros(2,1);
    theta(1) = kahanP2(s_hat, u, w_1);
    phi(1) = kahanP2(t_hat, v, w_1);
    theta(2) = kahanP2(s_hat, u, w_2);
    phi(2) = kahanP2(t_hat, v, w_2);
end