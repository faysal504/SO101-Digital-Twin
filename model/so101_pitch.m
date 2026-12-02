function beta = so101_pitch(K, q)
%SO101_PITCH  Approach angle of the gripper below horizontal (rad) for configuration q.
%   K = so101_kin(model).  Positive = gripper pointing downwards.
th3 = K.e(1) * q(2) + K.e(2) * q(3) + K.e(3) * q(4);
beta = -(angle(K.v3) + th3);
beta = mod(beta + pi, 2 * pi) - pi;
end
