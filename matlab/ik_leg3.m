function theta = ik_leg3(pos, L, knee_back)
%IK_LEG3  3-DOF inverse kinematics (hip, knee, ankle roll).
%   theta = IK_LEG3(pos, L) returns [hip; knee; ankle_roll] in rad.
%   pos = [x; y; z] in cm.
%   L = [L1; L2; L_foot] in cm.
%   knee_back = true (default) = knee bends backward (natural).

x = pos(1); y = pos(2); z = pos(3);
L1 = L(1); L2 = L(2); Lf = L(3);
if nargin < 3, knee_back = true; end

% Ankle roll from z offset
t3 = asin(max(min(z / Lf, 1), -1));

% 2-DOF IK in sagittal plane (same as original ik_leg)
r = sqrt(x^2 + y^2);
cos_t2 = (r^2 - L1^2 - L2^2) / (2 * L1 * L2);
cos_t2 = max(min(cos_t2, 1), -1);
sin_t2 = sqrt(1 - cos_t2^2);
if knee_back
    sin_t2 = -sin_t2;
end
t2 = atan2(sin_t2, cos_t2);
t1 = atan2(y, x) - atan2(L2 * sin_t2, L1 + L2 * cos_t2);

theta = [t1; t2; t3];
end
