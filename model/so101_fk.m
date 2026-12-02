function [T, Ttcp] = so101_fk(model, q)
%SO101_FK  Forward kinematics of the SO-101 digital twin.
%
%   [T, Ttcp] = so101_fk(model, q)
%     q    = [q1 q2 q3 q4 q5 g]: joint angles in RADIANS (shoulder_pan, shoulder_lift,
%            elbow_flex, wrist_flex, wrist_roll) and gripper opening g in MILLIMETRES.
%            g may be omitted (the home opening is used).
%     T    1x9 cell of 4x4 homogeneous transforms (base frame, mm) of the link frames:
%            1 base, 2 shoulder, 3 upper_arm, 4 lower_arm, 5 wrist, 6 gripper,
%            7 finger_a, 8 finger_b, 9 pinion.
%            Link frames 2..6 are also the joint frames of joints 1..5 (joint axis = local Z).
%     Ttcp 4x4 transform of the tool centre point (between the finger pads):
%            Z = approach direction, Y = finger opening direction.
%
%   Each joint: T_child = T_parent * T0 * Rz(q)   (same convention as URDF).
if numel(q) < 6, q(6) = model.home(6); end
T = cell(1, 9);
T{1} = eye(4);
for j = 1:5
    T{j + 1} = T{j} * model.joint(j).T0 * rotz4(q(j));
end
G = T{6};
d = (q(6) - model.gripper.gCad) / 2;                 % displacement of each finger
T{7} = G * trans4([0 d 0]);
T{8} = G * trans4([0 -d 0]);
if model.gripper.pinionRadius > 0
    th = model.gripper.pinionSign * d / model.gripper.pinionRadius;
    k = model.gripper.pinionAxis(:) / norm(model.gripper.pinionAxis);
    K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
    R = eye(3) + sin(th) * K + (1 - cos(th)) * (K * K);
    p = model.gripper.pinionPoint(:);
    T{9} = G * [R, p - R * p; 0 0 0 1];
else
    T{9} = G;
end
Ttcp = G * model.T_tcp;
end

function T = rotz4(a)
c = cos(a); s = sin(a);
T = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
end

function T = trans4(p)
T = eye(4); T(1:3, 4) = p(:);
end
