function results = so101_validate(makeFigures)
%SO101_VALIDATE  Phase 8 - automated validation of the SO-101 digital twin.
%
%   results = so101_validate()        run all tests, print a report, save docs/validation_report.md
%   results = so101_validate(false)   skip the figures
%
%   Every test prints PASS or FAIL with the measured numbers.
if nargin < 1, makeFigures = true; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'model'), fullfile(root, 'cad_import'));
model = so101_load_model();
P = so101_params();
K = so101_kin(model);
rng(42);
R = {}; nPass = 0; nFail = 0;
lim = K.lim; gl = model.gripper.lim;
randq = @() [lim(:, 1)' + rand(1, 5) .* diff(lim, 1, 2)', gl(1) + rand * diff(gl)];

%% 1. CAD reconstruction checks ------------------------------------------------
r = model.report;
check('Servo model = official STS3215 model (shaft 12.5 mm from body centre)', abs(r.servoShaftOffset - 12.5) < 0.05, ...
    sprintf('offset %.3f mm, housing %.1f x %.1f x %.1f mm', r.servoShaftOffset, r.servoHousingSize));
check('Official motor-3 placement fits your upper-arm screw holes', r.regUpperArm.matchedHoles >= 3 && r.regUpperArm.residuals(1) < 0.1, ...
    sprintf('%d holes, residuals %s mm', r.regUpperArm.matchedHoles, mat2str(round(r.regUpperArm.residuals, 3))));
check('Official motor-4 placement fits your forearm screw holes', r.regLowerArm.matchedHoles >= 2 && r.regLowerArm.residuals(1) < 0.1, ...
    sprintf('%d holes, residuals %s mm', r.regLowerArm.matchedHoles, mat2str(round(r.regLowerArm.residuals, 3))));
note('Official motor-2 placement vs your shoulder bracket', sprintf('closest holes %s mm (bracket differs slightly from the official part; official geometry used)', mat2str(round(r.regShoulder.best3, 2))));
check('Wrist-roll axis crosses the wrist-flex axis (SO-100 wrist)', abs(r.rollAxisMissesWristAxis) < 1e-6, sprintf('miss %.2e mm', r.rollAxisMissesWristAxis));
check('Wrist-roll axis perpendicular to wrist-flex axis', abs(r.wristRollAxisAngle_deg - 90) < 0.01, sprintf('%.4f deg', r.wristRollAxisAngle_deg));
check('Pan axis vertical', r.panAxisTilt_deg < 0.01, sprintf('tilt %.4f deg', r.panAxisTilt_deg));
check('Every CAD part belongs to a link', isempty(r.unassignedParts), sprintf('%d unassigned', numel(r.unassignedParts)));

%% 2. Links stay connected: each joint axis is fixed in its parent link ------------
worst = 0;
for t = 1:200
    qa = randq(); qb = randq();
    [Ta, ~] = so101_fk(model, qa); [Tb, ~] = so101_fk(model, qb);
    for j = 2:6
        Ra = Ta{j - 1} \ Ta{j}; Rb = Tb{j - 1} \ Tb{j};      % child frame seen from the parent
        dp = norm(Ra(1:3, 4) - Rb(1:3, 4));                  % joint origin must not move
        dz = norm(Ra(1:3, 3) - Rb(1:3, 3));                  % joint axis must not move
        worst = max([worst, dp, dz]);
    end
end
check('Links remain connected (joint origins/axes fixed in parent, 200 random poses)', worst < 1e-9, sprintf('max deviation %.1e', worst));

%% 3. Kinematic dimensions = official SO-101 URDF --------------------------------
Tj = @(j) [P.rpy(P.urdfJoint(j).rpy), P.urdfJoint(j).xyz(:); 0 0 0 1];
rz = @(a) [cos(a) -sin(a) 0 0; sin(a) cos(a) 0 0; 0 0 1 0; 0 0 0 1];
worst = 0;
for t = 1:100
    q = randq();
    T = so101_fk(model, q);
    S = Tj(1) * rz(q(1)); U = S * Tj(2) * rz(q(2)); L = U * Tj(3) * rz(q(3)); W = L * Tj(4) * rz(q(4));
    ours = {T{3}, T{4}, T{5}}; off = {U, L, W};
    for k = 1:3
        a = T{2} \ ours{k}; b = S \ off{k};                  % relative to the shoulder (pan) frame
        worst = max(worst, norm(a - b, 'fro'));
    end
end
check('Joints 1-4 identical to the official URDF chain (100 random poses)', worst < 1e-9, sprintf('max difference %.1e', worst));
check('Upper arm J2-J3 = 116.00 mm (official)', abs(K.L(1) - hypot(112.57, 28)) < 1e-6, sprintf('%.3f mm', K.L(1)));
check('Forearm J3-J4 = 135.00 mm (official)', abs(K.L(2) - hypot(134.9, 5.2)) < 1e-6, sprintf('%.3f mm', K.L(2)));
note('Wrist + tool J4-TCP (your SO-100 wrist + MG90S gripper, from CAD)', sprintf('%.2f mm', K.L(3)));
[~, Tt0] = so101_fk(model, [0 0 0 0 0 20]);
exp0 = [real(K.c2) + real(K.v1) + real(K.v2) + real(K.v3), K.delta, imag(K.c2) + imag(K.v1) + imag(K.v2) + imag(K.v3)];
check('Home-pose TCP = sum of the link vectors', norm(Tt0(1:3, 4)' - exp0) < 1e-9, sprintf('TCP (%.2f, %.2f, %.2f) mm', Tt0(1:3, 4)));

%% 4. Units ----------------------------------------------------------------------
check('Units are millimetres (servo housing length 45.2 mm)', abs(r.servoHousingSize(1) - 45.2) < 0.1, sprintf('%.2f mm', r.servoHousingSize(1)));

%% 5. FK -> IK -> FK round trip (fixed approach angle) ---------------------------
nOK = 0; nTry = 0; maxErr = 0; maxLim = 0;
while nTry < 400
    q = randq(); q(6) = 20;
    if so101_collision(model, q).any, continue; end
    nTry = nTry + 1;
    [~, Tt] = so101_fk(model, q);
    [qs, info] = so101_ik(model, Tt(1:3, 4)', struct('q0', q, 'pitch', so101_pitch(K, q)));
    if ~info.reachable, continue; end
    [~, Ts] = so101_fk(model, qs);
    maxErr = max(maxErr, norm(Ts(1:3, 4) - Tt(1:3, 4)));
    maxLim = max([maxLim, max(lim(:, 1)' - qs(1:5)), max(qs(1:5) - lim(:, 2)')]);
    nOK = nOK + 1;
end
check('IK round trip with fixed approach angle (400 random collision-free poses)', nOK == nTry && maxErr < 1e-6, ...
    sprintf('%d/%d solved, max error %.1e mm', nOK, nTry, maxErr));
check('IK solutions respect the joint limits', maxLim <= 1e-9, sprintf('max violation %.1e rad', max(maxLim, 0)));

%% 6. Automatic approach angle on reachable targets ------------------------------
nOK = 0; nTry = 0; maxErr = 0; tIK = 0;
while nTry < 150
    q = randq(); q(6) = 20;
    if so101_collision(model, q).any, continue; end
    nTry = nTry + 1;
    [~, Tt] = so101_fk(model, q);
    tic; [qs, info] = so101_ik(model, Tt(1:3, 4)', struct('q0', model.home)); tIK = tIK + toc;
    if info.reachable
        [~, Ts] = so101_fk(model, qs); maxErr = max(maxErr, norm(Ts(1:3, 4) - Tt(1:3, 4))); nOK = nOK + 1;
    end
end
check('Automatic IK finds every reachable target (150 targets)', nOK == nTry && maxErr < 1e-6, ...
    sprintf('%d/%d, max error %.1e mm, mean time %.0f ms', nOK, nTry, maxErr, tIK / nTry * 1000));

%% 7. Unreachable targets are reported -------------------------------------------
far = [600 0 150; 0 0 800; -500 300 50];
ok = true; msgs = {};
for i = 1:size(far, 1)
    [~, info] = so101_ik(model, far(i, :)); ok = ok && ~info.reachable; msgs{end+1} = info.message; %#ok<AGROW>
end
check('Targets beyond the reach are rejected', ok, msgs{1});
[~, info] = so101_ik(model, [200 0 -40]);
check('Targets below the table are rejected', ~info.reachable, info.message);
[q, info] = so101_ik(model, [250 0 150], struct('pitch', deg2rad(-80)));
check('Impossible approach angle is rejected or solved within limits', ~info.reachable || all(q(1:5) >= lim(:, 1)' & q(1:5) <= lim(:, 2)'), info.message);

%% 8. Collision detection -------------------------------------------------------------
c0 = so101_collision(model, model.home);
c1 = so101_collision(model, [0 deg2rad(100) 0 0 0 20]);
check('Home pose is collision free', ~c0.any, 'no contact');
check('Arm leaning into the table is detected', c1.table, sprintf('links: %s', strjoin(c1.links, ', ')));

%% 9. Gripper ---------------------------------------------------------------------
g = model.gripper;
[gap0, cen0] = padGap(model, 0); [gapM, cenM] = padGap(model, g.lim(2));
check('Gripper closed (g = 0): pads touch', abs(gap0) < 0.05, sprintf('gap %.3f mm', gap0));
check('Gripper fully open: gap equals the commanded opening', abs(gapM - g.lim(2)) < 0.05, sprintf('gap %.3f mm at g = %.1f mm', gapM, g.lim(2)));
check('Fingers stay symmetric about the TCP', max(abs([cen0 cenM])) < 0.5, sprintf('centre offset %.3f / %.3f mm', cen0, cenM));
note('Gripper pinion (from CAD)', sprintf('%d teeth, tip radius %.2f mm -> pitch radius %.2f mm (servo angle estimate)', ...
    model.report.pinion.teeth, model.report.pinion.tipRadius, g.pinionRadius));

%% 10. Distance formula --------------------------------------------------------------
q = randq(); [~, Tt] = so101_fk(model, q); p = Tt(1:3, 4);
check('Distance = sqrt(X^2+Y^2+Z^2)', abs(sqrt(sum(p.^2)) - norm(p)) < 1e-12, sprintf('%.3f mm', norm(p)));

%% 11. Workspace ------------------------------------------------------------------------
n = 20000; Pw = zeros(n, 3);
for i = 1:n
    q = randq(); [~, Tt] = so101_fk(model, q); Pw(i, :) = Tt(1:3, 4)';
end
Pw = Pw(Pw(:, 3) >= 0, :);
rho = hypot(Pw(:, 1), Pw(:, 2));
note('Workspace (TCP, joint limits only, Z >= 0)', sprintf('max horizontal reach %.0f mm, max height %.0f mm, max distance %.0f mm', ...
    max(rho), max(Pw(:, 3)), max(vecnorm(Pw, 2, 2))));
note('Theoretical max reach from the shoulder-lift axis', sprintf('%.1f mm (J2-J3 + J3-J4 + J4-TCP)', sum(K.L)));

%% 12. Performance ------------------------------------------------------------------------
tic; for i = 1:500, so101_fk(model, randq()); end; tFK = toc / 500;
tic; for i = 1:100, so101_collision(model, randq()); end; tC = toc / 100;
note('Timing', sprintf('FK %.3f ms, collision check %.2f ms', tFK * 1000, tC * 1000));

%% report
fprintf('\n%d passed, %d failed\n', nPass, nFail);
results = struct('passed', nPass, 'failed', nFail, 'lines', {R});
docs = fullfile(root, 'docs'); if ~exist(docs, 'dir'), mkdir(docs); end
fid = fopen(fullfile(docs, 'validation_report.md'), 'w');
fprintf(fid, '# SO-101 digital twin - validation report\n\nGenerated %s by `tests/so101_validate.m`.\n\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
fprintf(fid, '**Result: %d passed, %d failed.**\n\n| | Test | Result |\n|---|---|---|\n', nPass, nFail);
for i = 1:numel(R), fprintf(fid, '| %s | %s | %s |\n', R{i}{1}, R{i}{2}, strrep(R{i}{3}, '|', '/')); end
fclose(fid);
if makeFigures, figures(model, Pw, docs); end

    function check(name, cond, detail)
        if cond, tag = 'PASS'; nPass = nPass + 1; else, tag = 'FAIL'; nFail = nFail + 1; end
        fprintf('[%s] %s - %s\n', tag, name, detail);
        R{end+1} = {tag, name, detail};
    end
    function note(name, detail)
        fprintf('[INFO] %s - %s\n', name, detail);
        R{end+1} = {'INFO', name, detail};
    end
end

function [gap, centre] = padGap(model, g)
% Gap between the inner faces of the two finger pads along the opening direction,
% and the offset of the gap centre from the TCP / roll axis, after moving the
% fingers through the forward kinematics to opening g.
[T, Tt] = so101_fk(model, [0 0 0 0 0 g]);
G = T{6};
yA = model.gripper.padInnerCad(1); yB = model.gripper.padInnerCad(2);    % at the CAD opening, gripper frame
pA = T{7} * [0; yA; 0; 1]; pB = T{8} * [0; yB; 0; 1];                    % moved with the fingers
yG = G(1:3, 2);
gap = (pA(1:3) - pB(1:3))' * yG;
centre = ((pA(1:3) + pB(1:3)) / 2 - Tt(1:3, 4))' * yG;
end

function figures(model, Pw, docs)
f = figure('Visible', 'off', 'Position', [0 0 1400 600], 'Color', 'w');
subplot(1, 2, 1);
scatter(hypot(Pw(:, 1), Pw(:, 2)) .* sign(Pw(:, 1) + 1e-9), Pw(:, 3), 3, Pw(:, 3), 'filled', 'MarkerFaceAlpha', 0.3);
axis equal; grid on; xlabel('signed horizontal distance from pan axis (mm)'); ylabel('Z (mm)');
title('TCP workspace - side view (joint limits, Z >= 0)');
subplot(1, 2, 2);
scatter(Pw(:, 1), Pw(:, 2), 3, Pw(:, 3), 'filled', 'MarkerFaceAlpha', 0.3);
axis equal; grid on; xlabel('X (mm)'); ylabel('Y (mm)'); title('TCP workspace - top view'); colormap(turbo); colorbar;
exportgraphics(f, fullfile(docs, 'workspace.png'), 'Resolution', 100); close(f);
poses = deg2rad([0 0 0 0 0; 45 -30 40 50 0; -60 40 -60 70 90; 20 -80 90 -40 -45]);
f = figure('Visible', 'off', 'Position', [0 0 1600 1100], 'Color', 'w');
for k = 1:4
    ax = subplot(2, 2, k); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
    q = [poses(k, :), 25];
    [T, Tt] = so101_fk(model, q);
    for i = 1:numel(model.links)
        for m = model.links(i).mesh
            V = double(m.V) * T{i}(1:3, 1:3)' + T{i}(1:3, 4)';
            patch(ax, 'Vertices', V, 'Faces', double(m.F), 'FaceColor', m.color, 'EdgeColor', 'none', ...
                'FaceLighting', 'gouraud', 'BackFaceLighting', 'lit', 'AmbientStrength', 0.45);
        end
    end
    for i = 1:6
        o = T{i}(1:3, 4); cc = 'rgb';
        for a = 1:3, e = o + 45 * T{i}(1:3, a); plot3(ax, [o(1) e(1)], [o(2) e(2)], [o(3) e(3)], cc(a), 'LineWidth', 2); end
    end
    patch(ax, [-250 450 450 -250], [-350 -350 350 350], [0 0 0 0], [0.9 0.88 0.82], 'FaceAlpha', 0.4, 'EdgeColor', 'none');
    view(ax, [-38 22]); camlight(ax, 'headlight'); xlim(ax, [-250 450]); ylim(ax, [-350 350]); zlim(ax, [0 480]);
    p = Tt(1:3, 4);
    title(ax, sprintf('q = [%s] deg  ->  TCP (%.0f, %.0f, %.0f) mm, d = %.0f mm', num2str(round(rad2deg(q(1:5)))), p, norm(p)));
end
exportgraphics(f, fullfile(docs, 'poses.png'), 'Resolution', 80); close(f);
end
