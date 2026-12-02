function [q, info] = so101_ik(model, target, opts)
%SO101_IK  Analytic inverse kinematics for the TCP position (Cartesian control).
%
%   [q, info] = so101_ik(model, [x y z])            (mm, base frame)
%   [q, info] = so101_ik(model, [x y z], opts)
%     opts.q0        current configuration [q1..q5 g] (default model.home); used to
%                    pick the solution closest to the current pose and to keep the
%                    wrist roll and gripper unchanged
%     opts.pitch     approach angle of the gripper below horizontal, in RADIANS;
%                    NaN (default) = choose automatically
%     opts.collision true (default): reject solutions that hit the table or the base
%     opts.pitchStep step of the automatic pitch search (default 1 deg)
%
%   q     6-element configuration (the input q0 if no solution exists)
%   info  .reachable (logical) .message (char) .pitch (rad) .error (mm, FK check)
%         .nSolutions (number of valid solutions found)
%
%   Method: the arm has a pan joint and three parallel pitch joints, so for a
%   chosen approach pitch the wrist point is fixed and the shoulder/elbow
%   form a planar two-link chain with a closed-form solution (two elbow
%   branches).  Both arm directions (reaching forward or over the back) are
%   tried.  Every candidate is checked against the joint limits, verified with
%   the forward kinematics and checked for collisions.
if nargin < 3, opts = struct(); end
if ~isfield(opts, 'q0'), opts.q0 = model.home; end
if ~isfield(opts, 'pitch'), opts.pitch = NaN; end
if ~isfield(opts, 'collision'), opts.collision = true; end
if ~isfield(opts, 'pitchStep'), opts.pitchStep = deg2rad(1); end
q0 = opts.q0(:)'; if numel(q0) < 6, q0(6) = model.home(6); end
K = so101_kin(model);
p = target(:);
q = q0;
info = struct('reachable', false, 'message', '', 'pitch', NaN, 'error', NaN, 'nSolutions', 0);

rho2 = p(1)^2 + p(2)^2;
if rho2 < K.delta^2
    info.message = 'Target is too close to the pan axis (inside the sideways offset of the arm).';
    return
end
% reach test (independent of joint limits): distance from the shoulder-lift axis circle
reachMax = sum(K.L);
if ~isnan(opts.pitch), pitches = opts.pitch; else, pitches = -pi:opts.pitchStep:pi; end
cand = zeros(0, 6); geomOK = false;
for rs = [1 -1]
    r = rs * sqrt(rho2 - K.delta^2);
    q1 = K.s1 * (atan2(p(2), p(1)) - atan2(K.delta, r));
    q1 = wrapPi(q1);
    if q1 < K.lim(1, 1) || q1 > K.lim(1, 2), continue; end
    ct = r + 1i * p(3);
    for beta = pitches
        % Planar chain (complex numbers, u forward + i*w up):
        %   tcp = c2 + v1*e^{i th1} + v2*e^{i th2} + v3*e^{i th3}
        %   th1 = e2*q2,  th2 = th1 + e3*q3,  th3 = th2 + e4*q4
        % approach pitch below horizontal: beta = -(angle(v3) + th3)
        th3 = -beta - angle(K.v3);
        c4 = ct - K.v3 * exp(1i * th3);                   % wrist point (on the J4 axis)
        [th1, th2, ok] = twoLink(c4 - K.c2, K.v1, K.v2);
        if ~ok, continue; end
        geomOK = true;
        for b = 1:2
            q2 = th1(b) / K.e(1);
            q3 = (th2(b) - th1(b)) / K.e(2);
            q4 = (th3 - th2(b)) / K.e(3);
            qq = [q1, wrapPi(q2), wrapPi(q3), wrapPi(q4), q0(5), q0(6)];
            if any(qq(1:4) < K.lim(1:4, 1)' - 1e-9) || any(qq(1:4) > K.lim(1:4, 2)' + 1e-9), continue; end
            cand(end+1, :) = qq; %#ok<AGROW>
        end
    end
end
if isempty(cand)
    if ~geomOK
        dmin = minPlanarDistance(p, K);
        if dmin > 0
            info.message = sprintf('Target is out of reach (about %.0f mm beyond the arm''s maximum extension).', dmin);
        else
            info.message = 'Target cannot be reached with the requested gripper pitch.';
        end
        if ~isnan(opts.pitch), info.message = [info.message ' Try the automatic approach angle.']; end
    else
        info.message = 'Target is within reach but every solution violates a joint limit.';
    end
    return
end
% rank candidates by closeness to the current pose, then verify (FK) and
% collision-check them in that order; the first valid one is returned
w = [1 1 1 0.6 0 0];
[~, order] = sort(sum(w .* (cand - q0).^2, 2));
nCollide = 0;
for i = order(:)'
    [T, Tt] = so101_fk(model, cand(i, :));
    e = norm(Tt(1:3, 4) - p);
    if e > 1e-6, continue; end
    if opts.collision && so101_collision(model, cand(i, :), T).any
        nCollide = nCollide + 1; continue;
    end
    q = cand(i, :);
    info.reachable = true;
    info.nSolutions = size(cand, 1);
    info.error = e;
    info.pitch = so101_pitch(K, q);
    info.message = sprintf('Solved (%d joint-limit-valid candidates); chose the one closest to the current pose.', size(cand, 1));
    return
end
if nCollide > 0
    info.message = 'Every solution for this target would collide with the table or the robot base.';
else
    info.message = 'Internal check failed: no solution reproduced the target.';
end
end

function [t2, t3, ok] = twoLink(d, v1, v2)
% Solve v1*exp(i t2) + v2*exp(i t3) = d for the absolute rotations t2, t3 (two branches).
L1 = abs(v1); L2 = abs(v2); a1 = angle(v1); a2 = angle(v2);
D = abs(d);
c = (D^2 - L1^2 - L2^2) / (2 * L1 * L2);
ok = abs(c) <= 1 + 1e-12;
t2 = [NaN NaN]; t3 = [NaN NaN];
if ~ok, return; end
c = max(-1, min(1, c));
g = acos(c);                         % angle between link 1 and link 2 directions
for b = 1:2
    gb = (3 - 2 * b) * g;            % +g, -g
    A = angle(d) - angle(L1 + L2 * exp(1i * gb));   % absolute direction of link 1
    B = A + gb;                                      % absolute direction of link 2
    t2(b) = A - a1;                  % rotation applied to v1
    t3(b) = B - a2;                  % rotation applied to v2
end
end

function dmin = minPlanarDistance(p, K)
% how far the target is outside the reachable shell (0 if inside)
r = sqrt(max(p(1)^2 + p(2)^2 - K.delta^2, 0));
dmin = abs((r + 1i * p(3)) - K.c2) - sum(K.L);
dmin = max(dmin, 0);
end

function a = wrapPi(a)
a = mod(a + pi, 2 * pi) - pi;
end
