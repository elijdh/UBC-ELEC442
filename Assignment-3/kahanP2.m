function theta = kahanP2(s_hat, u, v)
    % Angle theta in (-pi, pi] that rotates u onto v about axis s_hat.
    % NaN if no solution, or if u is on the axis (any angle works).
    
    tolerance = 1e-9;
    
    % NaN if: u, v don't point along the axis by the same amount,
    % u is on the axis, or u, v are different lengths
    if abs(dot(s_hat,u) - dot(s_hat,v)) > tolerance || norm(cross(s_hat, u)) < tolerance || abs(norm(u) - norm(v)) > tolerance
        theta = NaN;
        return;
    end
    
    % crossing with s_hat drops the part along the axis,
    % so we measure the angle looking down the axis
    numer = cross(s_hat, u - v);
    denom = cross(s_hat, u + v);
    theta = 2 * atan(norm(numer) / norm(denom));
    
    % flip sign if rotation goes the other way
    if dot(v, numer) < 0
        theta = -theta;
    end
end