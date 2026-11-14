function DH = DH_homog(a, alpha, d, theta)
% Returns the 4x4 homogeneous transform (i-1)T(i) for one row of the D-H table.
% Inputs: a, d (mm); alpha, theta (radians).
% Student Name: Elijah Chang

DH = [cos(theta), -sin(theta) * cos(alpha), sin(theta) * sin(alpha), a * cos(theta);
    sin(theta), cos(theta) * cos(alpha), -cos(theta) * sin(alpha), a * sin(theta);
    0, sin(alpha), cos(alpha), d;
    0, 0, 0, 1];
   
end