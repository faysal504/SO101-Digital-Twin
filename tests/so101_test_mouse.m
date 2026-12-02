function so101_test_mouse()
%SO101_TEST_MOUSE  Checks the mouse-drag behaviour with simulated mouse rays.
%   No real mouse is needed: a "mouse ray" is a line through a chosen 3-D point
%   along the viewing direction, exactly what the axes report while you drag.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'model'), fullfile(root, 'cad_import'), fullfile(root, 'app'));
app = SO101DigitalTwin(so101_load_model());
cleanup = onCleanup(@() delete(app));
nP = 0; nF = 0;
ray = @(X, d) deal(X(:) - 600 * d(:), X(:) + 600 * d(:));
rot = @(k, t) cosd(t) * eye(3) + sind(t) * [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0] + (1 - cosd(t)) * (k(:) * k(:)');

% 1) J1: look straight down, grab the shoulder 40 mm in front of the pan axis, drag 30 deg anticlockwise
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); o = T{2}(1:3, 4); d = [0; 0; -1];
app.beginDrag(2, 'normal', o + [40; 0; 0], d);
for a = linspace(0, 30, 12), [F, B] = ray(o + 40 * [cosd(a); sind(a); 0], d); app.dragStep(F, B); end
app.endDrag(); s = app.state();
check('Drag the shoulder 30 deg around the pan axis (top view)', abs(s.jointsDeg(1) + 30) < 1e-6, ...
    sprintf('J1 = %.3f deg (official sign: anticlockwise = negative); gripper heading %.3f deg', s.jointsDeg(1), s.yawPitchRollDeg(1)));

% 2) J2: side view (looking along the pitch axis), drag the elbow end of the upper arm 20 deg forward
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); o2 = T{3}(1:3, 4); a2 = T{3}(1:3, 3); P0 = T{4}(1:3, 4);
app.beginDrag(3, 'normal', P0, a2);
for t = linspace(0, 20, 10), [F, B] = ray(o2 + rot(a2, t) * (P0 - o2), a2); app.dragStep(F, B); end
app.endDrag(); s = app.state();
check('Drag the upper arm 20 deg (side view)', abs(s.jointsDeg(2) - 20) < 1e-6, sprintf('J2 = %.3f deg', s.jointsDeg(2)));

% 3) J2 seen edge-on (top view): the motion along the arm's path is used instead
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); o2 = T{3}(1:3, 4); a2 = T{3}(1:3, 3); P0 = T{4}(1:3, 4); d = [0; 0; -1];
r0 = P0 - o2; r0 = r0 - (r0' * a2) * a2; tg = cross(a2, r0); tg = tg / norm(tg);
expected = rad2deg(20 * tg(1) / norm(r0));
app.beginDrag(3, 'normal', P0, d);
[F, B] = ray(P0 + [20; 0; 0], d); app.dragStep(F, B); app.endDrag(); s = app.state();
check('Drag the upper arm from the top view (edge-on joint)', abs(s.jointsDeg(2) - expected) < 1e-6, ...
    sprintf('J2 = %.3f deg (expected %.3f)', s.jointsDeg(2), expected));

% 4) Gripper: side view, drag it 50 mm back and 80 mm down -> IK, approach angle kept
app.setJoints([0 0 0 0 0], 20);
[~, Tt] = so101_fk(app.Model, app.Q); p = Tt(1:3, 4); d = [0; 1; 0];
app.beginDrag(6, 'normal', p, d);
for t = linspace(0, 1, 15), [F, B] = ray(p + t * [-50; 0; -80], d); app.dragStep(F, B); end
app.endDrag(); s = app.state();
err = norm(s.tcp_mm(:) - (p + [-50; 0; -80]));
check('Drag the gripper 50 mm back / 80 mm down (IK)', err < 1e-6 && abs(s.approachPitchDeg) < 1e-6, ...
    sprintf('TCP (%.2f, %.2f, %.2f) mm, error %.1e mm, approach angle %.2f deg', s.tcp_mm, err, s.approachPitchDeg));

% 5) Shift + drag on the gripper -> wrist roll only; the TCP must not move
app.setJoints([0 -20 40 30 0], 20);
T = so101_fk(app.Model, app.Q); G = T{6}; o5 = G(1:3, 4); a5 = G(1:3, 3); P0 = o5 + 30 * G(1:3, 2);
[~, Tt0] = so101_fk(app.Model, app.Q);
app.beginDrag(6, 'extend', P0, a5);
for t = linspace(0, 40, 10), [F, B] = ray(o5 + rot(a5, t) * (P0 - o5), a5); app.dragStep(F, B); end
app.endDrag(); s = app.state();
check('Shift + drag the gripper = wrist roll 40 deg, TCP fixed', abs(s.jointsDeg(5) - 40) < 1e-6 && norm(s.tcp_mm(:) - Tt0(1:3, 4)) < 1e-9, ...
    sprintf('J5 = %.3f deg, TCP moved %.1e mm', s.jointsDeg(5), norm(s.tcp_mm(:) - Tt0(1:3, 4))));

% 6) Right-button drag on a finger -> opening changes by twice the finger movement
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); G = T{6}; y = G(1:3, 2); P0 = G(1:3, 4) + 25 * y; d = G(1:3, 1);
app.beginDrag(7, 'alt', P0, d);
[F, B] = ray(P0 + 5 * y, d); app.dragStep(F, B); app.endDrag(); s = app.state();
check('Right-drag a finger 5 mm outwards = opening +10 mm', abs(s.gripperOpening_mm - 30) < 1e-9, sprintf('opening %.3f mm', s.gripperOpening_mm));

% 7) Joint limit while dragging
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); o = T{2}(1:3, 4); d = [0; 0; -1];
app.beginDrag(2, 'normal', o + [40; 0; 0], d);
for a = linspace(0, 150, 40), [F, B] = ray(o + 40 * [cosd(a); sind(a); 0], d); app.dragStep(F, B); end
app.endDrag(); s = app.state();
check('Dragging past a joint limit stops at the limit', abs(s.jointsDeg(1) + 110) < 0.01, sprintf('J1 = %.2f deg (limit -110)', s.jointsDeg(1)));

% 8) Collision blocking while dragging the upper arm forward into the table
app.setJoints([0 0 0 0 0], 20);
T = so101_fk(app.Model, app.Q); o2 = T{3}(1:3, 4); a2 = T{3}(1:3, 3); P0 = T{4}(1:3, 4);
app.beginDrag(3, 'normal', P0, a2);
for t = linspace(0, 80, 41), [F, B] = ray(o2 + rot(a2, t) * (P0 - o2), a2); app.dragStep(F, B); end
app.endDrag(); s = app.state();
check('Dragging into the table is blocked', ~s.collision.any && s.jointsDeg(2) > 40 && s.jointsDeg(2) < 47, ...
    sprintf('J2 stopped at %.1f deg, collision = %d', s.jointsDeg(2), s.collision.any));

% 9) The real mouse callbacks run without errors (press / move / release with fake events)
p = findall(app.Fig, 'Type', 'patch');
pk = p(arrayfun(@(h) isequal(h.UserData, 3), p)); pk = pk(1);
ok = true; msg = 'hover, press, move, release on the arm and on empty space';
hints = {};
try
    app.Fig.WindowButtonMotionFcn(app.Fig, struct('HitObject', pk));          % hover over the upper arm
    hints{end+1} = app.hintText();
    app.Fig.WindowButtonDownFcn(app.Fig, struct('HitObject', pk));            % robot press -> left to the part
    pk.ButtonDownFcn(pk, struct('IntersectionPoint', T{4}(1:3, 4)'));         % the part starts the drag
    hints{end+1} = app.hintText();
    app.Fig.WindowButtonMotionFcn(app.Fig, struct('HitObject', pk));
    hints{end+1} = app.hintText();
    app.Fig.WindowButtonUpFcn(app.Fig, []);
    ax = findall(app.Fig, 'Type', 'axes');
    app.Fig.WindowButtonDownFcn(app.Fig, struct('HitObject', ax(1)));         % empty space -> view drag
    app.Fig.WindowButtonMotionFcn(app.Fig, struct('HitObject', ax(1)));
    hints{end+1} = app.hintText();
    app.Fig.WindowButtonUpFcn(app.Fig, []);
catch e
    ok = false; msg = e.message;
end
bad = hints(contains(hints, 'error', 'IgnoreCase', true));
if ~isempty(bad), ok = false; msg = bad{1}; end
check('Mouse callbacks run without errors', ok, msg);
fprintf('       hint bar showed: "%s"\n', strjoin(unique(hints, 'stable'), '" | "'));

fprintf('\n%d passed, %d failed\n', nP, nF);

    function check(name, cond, detail)
        if cond, tag = 'PASS'; nP = nP + 1; else, tag = 'FAIL'; nF = nF + 1; end
        fprintf('[%s] %s - %s\n', tag, name, detail);
    end
end
