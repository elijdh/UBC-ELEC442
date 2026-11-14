function theta = kahanP1(s, t)
    % Angle between vectors s and t, in [0, pi]. NaN if either is zero length.
    
    tolerance = 1e-9;
    
    % zero vector has no direction -> no angle
    if norm(s) < tolerance || norm(t) < tolerance
        theta = NaN;
        return;
    end
    
    % normalize to unit length
    s_norm = s/norm(s);
    t_norm = t/norm(t);
    
    % half-angle formula, more accurate than acos for small angles
    theta = 2*atan(norm(s_norm - t_norm) / norm(s_norm + t_norm));
end