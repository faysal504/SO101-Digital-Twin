function K = so101_kin(model)
%SO101_KIN  Geometric parameters used by the analytic inverse kinematics.
%
%   The SO-101 is a pan joint followed by three parallel pitch joints (shoulder
%   lift, elbow flex, wrist flex) and a wrist roll whose axis passes through the
%   tool centre point (TCP).  The TCP position therefore depends only on q1..q4
%   and lies in a vertical "arm plane" offset sideways from the pan axis by
%   K.delta.  Everything is extracted from the forward kinematics at q = 0, so
%   the IK always matches so101_fk.
[T, Tt] = so101_fk(model, [0 0 0 0 0 model.home(6)]);
pJ2 = T{3}(1:3, 4); pJ3 = T{4}(1:3, 4); pJ4 = T{5}(1:3, 4); pT = Tt(1:3, 4);
yAx = [0; 1; 0];
e = zeros(1, 3);
for k = 3:5
    a = T{k}(1:3, 3);
    assert(abs(abs(a' * yAx) - 1) < 1e-9, 'Pitch axes are not parallel to the base Y axis at q = 0');
    e(k - 2) = -sign(a' * yAx);      % rotation about +Y by q maps (u + i w) -> (u + i w) * exp(-i q)
end
a1 = T{2}(1:3, 3);
assert(abs(abs(a1(3)) - 1) < 1e-9, 'Pan axis is not vertical');
assert(norm(T{2}(1:2, 4)) < 1e-9, 'Pan axis does not pass through the base origin');
K.s1 = sign(a1(3));                  % pan rotates about s1 * Z
K.e = e;                             % exponent signs for q2, q3, q4
K.c2 = pJ2(1) + 1i * pJ2(3);         % shoulder-lift axis in the arm plane (u forward, w up)
K.v1 = (pJ3(1) - pJ2(1)) + 1i * (pJ3(3) - pJ2(3));   % upper arm   J2 -> J3
K.v2 = (pJ4(1) - pJ3(1)) + 1i * (pJ4(3) - pJ3(3));   % forearm     J3 -> J4
K.v3 = (pT(1) - pJ4(1)) + 1i * (pT(3) - pJ4(3));     % wrist+tool  J4 -> TCP
K.delta = pT(2);                     % sideways offset of the arm plane (mm)
K.L = abs([K.v1 K.v2 K.v3]);
K.lim = reshape([model.joint.lim], 2, [])';
end
