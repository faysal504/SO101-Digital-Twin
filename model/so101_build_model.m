function model = so101_build_model(forceReimport)
%SO101_BUILD_MODEL  Build the kinematic + visual model of your SO-101 from arm_modified.STEP.
%
%   model = so101_build_model()        uses data/arm_modified_cad.mat if it exists
%   model = so101_build_model(true)    re-imports the STEP file first (about 1 minute)
%
%   The model is saved to data/so101_model.mat.  See so101_params for every
%   source.  Frames (all right-handed, millimetres):
%     base      origin on the pan axis at the table (lowest point of the robot),
%               Z up, X = forward (official SO-101 base x-axis), Y = left
%     shoulder, upper_arm, lower_arm, wrist : official SO-101 URDF link frames
%     gripper   on the wrist-roll axis, Z pointing back to the wrist,
%               Y = finger opening direction
%     tcp       between the finger pads: Z = approach direction, Y = opening direction
if nargin < 1, forceReimport = false; end
P = so101_params();
addpath(fullfile(P.root, 'cad_import'));
dataDir = fileparts(P.cadCache);
if ~exist(dataDir, 'dir'), mkdir(dataDir); end
if ~forceReimport && isfile(P.cadCache)
    S = load(P.cadCache, 'cad'); cad = S.cad;
else
    if ~isfile(P.stepFile), error('so101:step', 'STEP file not found: %s', P.stepFile); end
    cad = step_import(P.stepFile, struct('chordTol', P.chordTol));
    save(P.cadCache, 'cad');
end
occ = cad.occ; nOcc = numel(occ);
top = cell(nOcc, 1);
for k = 1:nOcc, p = strsplit(occ(k).path, '/'); top{k} = p{min(2, end)}; end
names = {occ.name}';
leaf = [occ.isLeaf]' & [occ.part]' > 0;
rep = struct();

%% 1. Servo frames ------------------------------------------------------------
isOutput = @(nm) strcmp(nm, P.cad.servoOutput{1}) || startsWith(nm, P.cad.servoOutput{2});
Tg = cell(1, 5); sOut = cell(1, 5); sBody = cell(1, 5);
for s = 1:5
    idx = find(strcmp(top, P.cad.servoGroups{s}) & leaf);
    o = cellfun(isOutput, names(idx));
    sOut{s} = idx(o); sBody{s} = idx(~o);
    Tg{s} = occ(idx(strcmp(names(idx), 'GE_27'))).T;
end
hp = zeros(0, 3);
for k = sBody{1}'
    if any(strcmp(names{k}, P.cad.servoHousing))
        hp = [hp; (xform(occ(k).T, cad.parts(occ(k).part).V) - Tg{1}(1:3, 4)') * Tg{1}(1:3, 1:3)]; %#ok<AGROW>
    end
end
hlo = min(hp); hhi = max(hp); zc = (hlo(3) + hhi(3)) / 2;
rep.servoHousingSize = hhi - hlo;
rep.servoShaftOffset = (hlo(1) + hhi(1)) / 2;          % official motor model: 12.5 mm
assert(abs(rep.servoShaftOffset - P.motorShaftXY(1)) < 0.2, 'Servo model does not match the official motor geometry');
refPt = @(s) Tg{s}(1:3, 4) + Tg{s}(1:3, 3) * (zc - P.motorJointZ);    % official joint origin on servo s
T_SG = [diag([-1 1 -1]), [P.motorShaftXY(:); zc]; 0 0 0 1];          % CAD gear frame in official motor frame
Tm = @(m) [P.rpy(P.urdfMotor(m).rpy), P.urdfMotor(m).xyz(:); 0 0 0 1];
Tj = @(j) [P.rpy(P.urdfJoint(j).rpy), P.urdfJoint(j).xyz(:); 0 0 0 1];
SH = servoHoles(cad, occ, sBody{1}, Tg{1});                             % servo screw holes (gear frame)

%% 2. Base frame ------------------------------------------------------------------
baseIdx = find(ismember(top, P.cad.base) & leaf);
xB = -Tg{1}(1:3, 1); xB(3) = 0; xB = xB / norm(xB);
zB = [0; 0; 1]; yB = cross(zB, xB);
zTable = inf;
for k = [baseIdx; sBody{1}]', zTable = min(zTable, min(xform(occ(k).T, cad.parts(occ(k).part).V) * [0; 0; 1])); end
pan = Tg{1}(1:3, 4);
T_wB = [xB yB zB [pan(1:2); zTable]; 0 0 0 1];
p1 = refPt(1); hPan = p1(3) - zTable;
T_B_BL = [eye(3), [-P.urdfJoint(1).xyz(1); -P.urdfJoint(1).xyz(2); hPan - P.urdfJoint(1).xyz(3)]; 0 0 0 1];
J0 = cell(1, 5);
J0{1} = T_B_BL * Tj(1); J0{2} = Tj(2); J0{3} = Tj(3); J0{4} = Tj(4);
rep.panAxisTilt_deg = acosd(abs(Tg{1}(3, 3)));
rep.hPan = hPan;

%% 3. Link frames in the CAD (world) ----------------------------------------------
% shoulder: z = -up, y = shoulder-lift axis (official), origin = pan joint origin
yS = Tg{2}(1:3, 3); yS(3) = 0; yS = yS / norm(yS); zS = -zB; xS = cross(yS, zS);
T_wS = [xS yS zS p1; 0 0 0 1];
yS_B = T_wB(1:3, 1:3)' * yS; q1cad = atan2(yS_B(1), yS_B(2));
rep.shoulderFrameCheck = norm(T_wB * J0{1} * rz(q1cad) - T_wS);
% upper arm and lower arm: rotation about the proximal axis registered with screw holes
T_UG3 = Tm(3) * T_SG; T_LG4 = Tm(4) * T_SG; T_SG2 = Tm(2) * T_SG;
hU = holderHoles(cad, occ, find(ismember(top, P.cad.upperArm) & leaf));
hL = holderHoles(cad, occ, find(ismember(top, P.cad.lowerArm) & leaf));
hS = holderHoles(cad, occ, find(ismember(top, P.cad.shoulder) & leaf));
[T_wU, rep.regUpperArm] = registerLink(refPt(2), Tg{2}(1:3, 3), Tg{2}(1:3, 1), T_UG3, SH, hU);
[T_wL, rep.regLowerArm] = registerLink(refPt(3), Tg{3}(1:3, 3), Tg{3}(1:3, 1), T_LG4, SH, hL);
rep.regShoulder = holeResidual(T_wS * T_SG2, SH, hS);                  % official motor 2 vs CAD bracket
% wrist (SO-100 part): origin on servo-4 axis, Y = back along the wrist-roll axis
zW = Tg{4}(1:3, 3); yW = Tg{5}(1:3, 3); yW = yW - (yW' * zW) * zW; yW = yW / norm(yW); xW = cross(yW, zW);
T_wW = [xW yW zW refPt(4); 0 0 0 1];
p5 = T_wW \ [refPt(5); 1];
J0{5} = [[-1 0 0; 0 0 1; 0 1 0], p5(1:3); 0 0 0 1];
rep.rollAxisMissesWristAxis = p5(1);                                     % 0 if the roll axis crosses the J4 axis
rep.wristRollAxisAngle_deg = acosd(abs(Tg{5}(1:3, 3)' * zW));

%% 4. Gripper ----------------------------------------------------------------------------
gIdx = find(ismember(top, P.cad.gripper) & leaf);
zG = Tg{5}(1:3, 3);
hornK = gIdx(strcmp(names(gIdx), P.cad.gripperServoHorn));
mg = occ(hornK).T(1:3, 3); pinPt = occ(hornK).T(1:3, 4);
jaw = cross(zG, mg); jaw = jaw / norm(jaw);
fk = gIdx(strcmp(names(gIdx), P.cad.finger)); pk = gIdx(strcmp(names(gIdx), P.cad.fingerPad));
cen = @(k) mean(xform(occ(k).T, cad.parts(occ(k).part).V), 1)';
% pair pads with fingers
if norm(cen(pk(1)) - cen(fk(1))) + norm(cen(pk(2)) - cen(fk(2))) > norm(cen(pk(1)) - cen(fk(2))) + norm(cen(pk(2)) - cen(fk(1)))
    pk = pk([2 1]);
end
if jaw' * (cen(pk(1)) - cen(pk(2))) < 0, fk = fk([2 1]); pk = pk([2 1]); end    % finger A = +jaw side
yG = jaw; xG = cross(yG, zG); oG = refPt(5);
T_wG = [xG yG zG oG; 0 0 0 1];
cMid = (cen(pk(1)) + cen(pk(2))) / 2;
tcpZ = (cMid - oG)' * zG;
rep.tcpOffAxis = norm((cMid - oG) - tcpZ * zG);
rep.padAxisAngle_deg = acosd(abs(jaw' * (cen(pk(1)) - cen(pk(2))) / norm(cen(pk(1)) - cen(pk(2)))));
T_G_tcp = [diag([-1 1 -1]), [0; 0; tcpZ]; 0 0 0 1];
prj = @(k) xform(occ(k).T, cad.parts(occ(k).part).V) * yG - oG' * yG;
gCad = min(prj(pk(1))) - max(prj(pk(2)));
padInner = [min(prj(pk(1))), max(prj(pk(2)))];      % inner faces of the pads along Y (gripper frame)
railK = gIdx(strcmp(names(gIdx), 'gripper_rail_base'));
rr = [min(prj(railK)), max(prj(railK))];
fa = [min(prj(fk(1))), max(prj(fk(1)))]; fb = [min(prj(fk(2))), max(prj(fk(2)))];
travelA = rr(2) - fa(2); travelB = fb(1) - rr(1);
gMax = gCad + 2 * min(travelA, travelB);
rep.gripper = struct('openingCAD', gCad, 'rail', rr, 'fingerA', fa, 'fingerB', fb, 'gMax', gMax);
% pinion: count teeth to get the pitch radius
gearK = gIdx(strcmp(names(gIdx), P.cad.pinion{1}));
[rp, zTeeth, rTip] = pinionRadius(xform(occ(gearK).T, cad.parts(occ(gearK).part).V), pinPt, mg);
rep.pinion = struct('teeth', zTeeth, 'tipRadius', rTip, 'pitchRadius', rp);
nAx = cross(mg, yG); sA = sign((cen(fk(1)) - pinPt)' * nAx);
pinionSign = -sA;                                       % rotation that opens the gripper

%% 5. Link meshes ---------------------------------------------------------------------
moving = [fk(:); pk(:)];
pinionIdx = gIdx(ismember(names(gIdx), P.cad.pinion));
% screws of the gripper follow the body they sit in
assignA = []; assignB = [];
for k = gIdx'
    if ismember(k, [moving; pinionIdx]) || ~isScrew(names{k}), continue; end
    c = cen(k);
    if inBox(c, [fk(1); pk(1)]), assignA(end+1) = k; elseif inBox(c, [fk(2); pk(2)]), assignB(end+1) = k; end %#ok<AGROW>
end
fixedG = setdiff(gIdx, [moving; pinionIdx; assignA(:); assignB(:)]);
L = struct('name', {}, 'mesh', {});
L(1).name = 'base';      L(1).mesh = meshFrom([baseIdx; sBody{1}], inv(T_wB), []);
L(2).name = 'shoulder';  L(2).mesh = meshFrom([find(ismember(top, P.cad.shoulder) & leaf); sOut{1}], inv(T_wS), []);
L(2).mesh = [L(2).mesh, meshFrom(sBody{2}, T_SG2 / Tg{2}, 'pose')];
L(3).name = 'upper_arm'; L(3).mesh = meshFrom([find(ismember(top, P.cad.upperArm) & leaf); sOut{2}], inv(T_wU), []);
L(3).mesh = [L(3).mesh, meshFrom(sBody{3}, T_UG3 / Tg{3}, 'pose')];
L(4).name = 'lower_arm'; L(4).mesh = meshFrom([find(ismember(top, P.cad.lowerArm) & leaf); sOut{3}], inv(T_wL), []);
L(4).mesh = [L(4).mesh, meshFrom(sBody{4}, T_LG4 / Tg{4}, 'pose')];
L(5).name = 'wrist';     L(5).mesh = meshFrom([find(ismember(top, P.cad.wrist) & leaf); sOut{4}; sBody{5}], inv(T_wW), []);
L(6).name = 'gripper';   L(6).mesh = meshFrom([fixedG(:); sOut{5}], inv(T_wG), []);
L(7).name = 'finger_a';  L(7).mesh = meshFrom([fk(1); pk(1); assignA(:)], inv(T_wG), []);
L(8).name = 'finger_b';  L(8).mesh = meshFrom([fk(2); pk(2); assignB(:)], inv(T_wG), []);
L(9).name = 'pinion';    L(9).mesh = meshFrom(pinionIdx, inv(T_wG), []);
used = [baseIdx; sBody{1}; find(ismember(top, [P.cad.shoulder P.cad.upperArm P.cad.lowerArm P.cad.wrist]) & leaf); ...
        sOut{1}; sOut{2}; sOut{3}; sOut{4}; sOut{5}; sBody{2}; sBody{3}; sBody{4}; sBody{5}; gIdx];
rep.unassignedParts = names(setdiff(find(leaf), used));

%% 6. Collision hulls (convex hull of every link; half-spaces of the base hull) -----------
for i = 1:numel(L)
    V = double(vertcat(L(i).mesh.V));
    if size(V, 1) >= 4
        kh = convhulln(V); L(i).hull = single(V(unique(kh(:)), :));
    else
        L(i).hull = single(V);
    end
end
Vb = double(vertcat(L(1).mesh.V)); kb = convhulln(Vb); cb = mean(Vb, 1);
Nf = cross(Vb(kb(:, 2), :) - Vb(kb(:, 1), :), Vb(kb(:, 3), :) - Vb(kb(:, 1), :), 2);
Nf = Nf ./ vecnorm(Nf, 2, 2);
flip = sum(Nf .* (cb - Vb(kb(:, 1), :)), 2) > 0; Nf(flip, :) = -Nf(flip, :);
bf = sum(Nf .* Vb(kb(:, 1), :), 2);
good = all(isfinite(Nf), 2);
model.baseHull = struct('A', Nf(good, :), 'b', bf(good));

%% 7. Assemble the model ---------------------------------------------------------------
pinG = T_wG \ [pinPt; 1]; mgG = T_wG(1:3, 1:3)' * mg;
for j = 1:5
    model.joint(j) = struct('name', P.jointNames{j}, 'label', P.jointLabels{j}, 'type', 'revolute', ...
        'T0', J0{j}, 'lim', P.urdfJoint(j).lim, 'unit', 'rad'); %#ok<AGROW>
end
model.gripper = struct('name', 'gripper', 'label', 'Gripper opening', 'type', 'prismatic', ...
    'lim', [0, round(gMax, 1)], 'gCad', gCad, 'padInnerCad', padInner, 'pinionRadius', rp, 'pinionPoint', pinG(1:3)', ...
    'pinionAxis', mgG', 'pinionSign', pinionSign);
model.links = L;
model.T_tcp = T_G_tcp;
model.zTable = 0;
model.home = [0 0 0 0 0 20];                              % q1..q5 (rad), gripper opening (mm)
model.cadPose.q1 = q1cad;
model.T_world_base_cad = T_wB;                            % for reference: base frame in CAD coordinates
model.report = rep;
model.info = sprintf(['SO-101 digital twin built %s from %s.\nJoints 1-4: official SO-101 URDF (so101_new_calib). ' ...
    'Wrist (SO-100 part), wrist roll axis, gripper and all meshes: your CAD.'], ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), P.stepFile);
save(P.modelFile, 'model');
fprintf('Model saved to %s\n', P.modelFile);

% =====================================================================
    function M = meshFrom(idx, Tlink, mode)
        % Tlink: for mode [] -> transform world->link; for 'pose' -> link<-gear, applied as Tlink*occ.T
        M = struct('name', {}, 'V', {}, 'F', {}, 'color', {});
        groups = containers.Map();
        for kk = idx(:)'
            if any(strcmp(names{kk}, P.cad.hiddenParts)), continue; end
            if strcmp(mode, 'pose'), T = Tlink * occ(kk).T; else, T = Tlink * occ(kk).T; end
            V = single(xform(T, cad.parts(occ(kk).part).V)); F = cad.parts(occ(kk).part).F;
            key = colorKey(kk);
            if isKey(groups, key)
                g = groups(key); g.F = [g.F; F + uint32(size(g.V, 1))]; g.V = [g.V; V]; groups(key) = g;
            else
                groups(key) = struct('V', V, 'F', F);
            end
        end
        ks = keys(groups);
        for ii = 1:numel(ks)
            g = groups(ks{ii});
            M(end+1) = struct('name', ks{ii}, 'V', g.V, 'F', g.F, 'color', P.color.(ks{ii})); %#ok<AGROW>
        end
    end
    function key = colorKey(kk)
        nm = names{kk}; tp = top{kk};
        if isScrew(nm) || isOutput(nm), key = 'metal';
        elseif any(strcmp(tp, P.cad.servoGroups)) || startsWith(nm, 'MG90'), key = 'servo';
        elseif strcmp(tp, 'PCB'), key = 'pcb';
        elseif any(strcmp(tp, P.cad.base)), key = 'base';
        elseif any(strcmp(tp, P.cad.gripper)), key = 'gripper';
        elseif any(strcmp(tp, P.cad.wrist)), key = 'wrist';
        else, key = 'printed';
        end
    end
    function tf = inBox(c, ks)
        tf = false;
        for kk = ks(:)'
            V = xform(occ(kk).T, cad.parts(occ(kk).part).V);
            if all(c' >= min(V) - 1) && all(c' <= max(V) + 1), tf = true; return; end
        end
    end
end

% ===================================================================== local
function V = xform(T, V)
V = double(V) * T(1:3, 1:3)' + T(1:3, 4)';
end

function tf = isScrew(nm)
tf = startsWith(nm, {'AS 14', 'BS 4168', 'DIN ', 'ISO ', 'CRFHTSTATI'}) || contains(nm, ' M2') || contains(nm, ' M3');
end

function R = rz(a)
R = [cos(a) -sin(a) 0 0; sin(a) cos(a) 0 0; 0 0 1 0; 0 0 0 1];
end

function SH = servoHoles(cad, occ, idx, Tg)
% screw holes of the servo housing in its gear frame: rows [centre(3) axis(3)]
SH = zeros(0, 6);
for k = idx(:)'
    C = cad.parts(occ(k).part).circles; if isempty(C), continue; end
    sel = C(:, 7) >= 0.75 & C(:, 7) <= 1.15;
    Cw = C(sel, 1:3) * occ(k).T(1:3, 1:3)' + occ(k).T(1:3, 4)'; Aw = C(sel, 4:6) * occ(k).T(1:3, 1:3)';
    SH = [SH; (Cw - Tg(1:3, 4)') * Tg(1:3, 1:3), Aw * Tg(1:3, 1:3)]; %#ok<AGROW>
end
SH = uniqueAxes(SH);
end

function H = holderHoles(cad, occ, idx)
H = zeros(0, 6);
for k = idx(:)'
    C = cad.parts(occ(k).part).circles; if isempty(C), continue; end
    sel = C(:, 7) >= 0.6 & C(:, 7) <= 1.3;
    H = [H; C(sel, 1:3) * occ(k).T(1:3, 1:3)' + occ(k).T(1:3, 4)', C(sel, 4:6) * occ(k).T(1:3, 1:3)']; %#ok<AGROW>
end
H = uniqueAxes(H);
end

function U = uniqueAxes(H)
U = zeros(0, 6);
for i = 1:size(H, 1)
    a = H(i, 4:6) / norm(H(i, 4:6)); c = H(i, 1:3); dup = false;
    for j = 1:size(U, 1)
        if abs(U(j, 4:6) * a') > 0.995
            dv = U(j, 1:3) - c; if norm(dv - (dv * a') * a) < 0.2, dup = true; break; end
        end
    end
    if ~dup, U(end+1, :) = [c a]; end %#ok<AGROW>
end
end

function d = radialMiss(Tw_gear, SH, H)
% for every servo hole: distance between its axis and the closest parallel holder-hole axis
hp = SH(:, 1:3) * Tw_gear(1:3, 1:3)' + Tw_gear(1:3, 4)'; ha = SH(:, 4:6) * Tw_gear(1:3, 1:3)';
d = inf(size(hp, 1), 1);
for i = 1:size(hp, 1)
    par = abs(H(:, 4:6) * ha(i, :)') > 0.995; if ~any(par), continue; end
    dv = H(par, 1:3) - hp(i, :);
    d(i) = min(vecnorm(dv - (dv * ha(i, :)') .* ha(i, :), 2, 2));
end
end

function r = holeResidual(Tw_gear, SH, H)
d = radialMiss(Tw_gear, SH, H); d = sort(d(isfinite(d)));
r = struct('best3', d(1:min(3, end))');
end

function [T, reg] = registerLink(o, z, e1, T_link_gear, SH, H)
% Find the rotation psi about the proximal axis that makes the official motor
% placement put the servo screw holes on the holder's screw holes.
z = z / norm(z); e1 = e1 - (e1' * z) * z; e1 = e1 / norm(e1); e2 = cross(z, e1);
frame = @(psi) [cos(psi) * e1 + sin(psi) * e2, cross(z, cos(psi) * e1 + sin(psi) * e2), z, o; 0 0 0 1];
score = @(psi) scoreOf(radialMiss(frame(psi) * T_link_gear, SH, H));
ps = deg2rad(0:0.1:359.9); sc = arrayfun(score, ps);
[~, i] = max(sc); psi0 = ps(i);
d0 = radialMiss(frame(psi0) * T_link_gear, SH, H); m = d0 < 0.4;
obj = @(psi) sum(min(radialMiss(frame(psi) * T_link_gear, SH, H), 0.4).^2 .* m);
psi = fminbnd(obj, psi0 - deg2rad(0.5), psi0 + deg2rad(0.5), optimset('TolX', 1e-9));
T = frame(psi);
d = radialMiss(T * T_link_gear, SH, H);
reg = struct('psi_deg', rad2deg(psi), 'matchedHoles', nnz(d < 0.3), 'residuals', sort(d(d < 0.3))');
end

function s = scoreOf(d)
ok = d < 0.3; s = nnz(ok) - 0.5 * mean([d(ok); 0]);
end

function [rp, zT, rTip] = pinionRadius(V, p0, ax)
% Count the teeth of the spur gear from its radial profile; module m = 2*rTip/(z+2), rp = m*z/2.
ax = ax / norm(ax); u = cross(ax, [1; 0; 0]); if norm(u) < 0.1, u = cross(ax, [0; 1; 0]); end
u = u / norm(u); w = cross(ax, u);
D = V - p0'; D = D - (D * ax) * ax';
r = hypot(D * u, D * w); th = atan2(D * w, D * u);
nb = 720; bins = floor((th + pi) / (2 * pi) * nb) + 1; bins(bins > nb) = nb;
prof = accumarray(bins, r, [nb 1], @max, 0);
rTip = max(prof);
good = prof > 0;
prof(~good) = interp1(find(good), prof(good), find(~good), 'nearest', 'extrap');
sp = sort(prof); thr = (rTip + sp(round(0.2 * numel(sp)))) / 2;
hi = prof > thr; zT = nnz(diff([hi; hi(1)]) == 1);
m = 2 * rTip / (zT + 2); rp = m * zT / 2;
end
