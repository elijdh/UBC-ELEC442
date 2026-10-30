function theta = kahanP4(a, b, c)
    % Outer angle between legs a and b of a triangle, in [0, pi].
    % NaN if a, b, c can't form a triangle.
    
    tolerance = 1e-9;
    
    % sides must be positive
    if a <= tolerance || b <= tolerance || c < -tolerance
        theta = NaN;
        return;
    end
    
    % triangle inequality (with tolerance for rounding)
    if a + b < c - tolerance || c < abs(a - b) - tolerance
        theta = NaN;
        return;
    end
    
    % clamp at 0 so rounding can't give sqrt a negative
    top    = max((a + b)^2 - c^2, 0);
    bottom = max(c^2 - (a - b)^2, 0);
    
    % half-angle formula; bottom = 0 gives atan(Inf) -> theta = pi
    theta = 2 * atan(sqrt(top / bottom));
end