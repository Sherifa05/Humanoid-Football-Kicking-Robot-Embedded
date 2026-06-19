function pos = fk_leg3(theta, L)
%FK_LEG3  3-DOF forward kinematics (hip, knee, ankle roll).
%   pos = FK_LEG3(theta, L) returns [x; y; z] in cm.
%   theta = [hip; knee; ankle_roll] in rad.
%     hip  (sagittal, 0=forward, -pi/2=down)
%     knee (sagittal, 0=straight, negative=bend back)
%     ankle_roll (coronal, positive=outward)
%   L = [L1; L2; L_foot] in cm.

t1 = theta(1); t2 = theta(2); t3 = theta(3);
L1 = L(1); L2 = L(2); Lf = L(3);

knee_x = L1 * cos(t1);
knee_y = L1 * sin(t1);

ankle_x = knee_x + L2 * cos(t1 + t2);
ankle_y = knee_y + L2 * sin(t1 + t2);

foot_z = Lf * sin(t3);

pos = [ankle_x; ankle_y; foot_z];
end
