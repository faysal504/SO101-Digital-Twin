function cad = step_import(stepFile, opts)
%STEP_IMPORT  Read a STEP (AP203/AP214) assembly and tessellate its B-rep solids.
%   Plain MATLAB - no toolboxes required.
%
%   cad = STEP_IMPORT(stepFile)
%   cad = STEP_IMPORT(stepFile, opts)
%       opts.chordTol  maximum chord error of the tessellation in mm (default 0.1)
%       opts.verbose   print progress (default true)
%
%   Output (all lengths in MILLIMETRES, whatever the unit of the file):
%     cad.parts(k).name     product name
%     cad.parts(k).V        Nx3 single  - vertices in the part's own coordinate system
%     cad.parts(k).F        Mx3 uint32  - triangles (1-based vertex indices)
%     cad.parts(k).circles  Kx7 double  - [centre(3) axis(3) radius] of every circular edge
%     cad.occ(k).name       product name of the occurrence
%     cad.occ(k).path       'root/child/.../name'
%     cad.occ(k).depth      0 = root
%     cad.occ(k).isLeaf     true if the occurrence has no children
%     cad.occ(k).T          4x4 homogeneous transform: part coordinates -> root (mm)
%     cad.occ(k).part       index into cad.parts (0 = no solid geometry)
%     cad.lengthUnit        unit declared in the file ('cm', 'mm', ...)
%     cad.stats             counts of tessellated face types
%
%   Supported geometry
%     surfaces : PLANE, CYLINDRICAL_SURFACE, CONICAL_SURFACE, SPHERICAL_SURFACE,
%                TOROIDAL_SURFACE, B_SPLINE_SURFACE_WITH_KNOTS (incl. rational)
%     curves   : LINE, CIRCLE, ELLIPSE, B_SPLINE_CURVE_WITH_KNOTS (incl. rational),
%                SURFACE_CURVE / SEAM_CURVE
%   Any face whose surface cannot be handled is triangulated on its best-fit
%   plane and counted in cad.stats.fallback.
%
%   Method: every face boundary is sampled (chord tolerance), mapped into the
%   parameter plane of its surface, triangulated there with POLYSHAPE /
%   DELAUNAYTRIANGULATION, and mapped back onto the exact surface.

if nargin < 2, opts = struct(); end
if ~isfield(opts, 'chordTol'), opts.chordTol = 0.1; end
if ~isfield(opts, 'verbose'),  opts.verbose  = true; end

q_t0 = tic;
q_ws = warning;
q_cleanup = onCleanup(@() warning(q_ws));
for q_id = {'MATLAB:polyshape:repairedBySimplify', 'MATLAB:polyshape:boolOperationFailed', ...
        'MATLAB:polyshape:boundary3Points', 'MATLAB:polyshape:boundaryLessThan2Points', ...
        'MATLAB:delaunayTriangulation:DupPtsWarnId', 'MATLAB:delaunayTriangulation:ConsSplitPtWarnId', ...
        'MATLAB:delaunayTriangulation:DupConsWarnId', 'MATLAB:delaunayTriangulation:ConsConsSplitWarnId', ...
        'MATLAB:triangulation:PtsNotInTriWarnId'}
    warning('off', q_id{1});
end

%% 1. Parse the DATA section --------------------------------------------
q_txt = fileread(stepFile);
q_i1 = strfind(q_txt, 'DATA;'); q_i2 = strfind(q_txt, 'ENDSEC;'); q_i2 = q_i2(q_i2 > q_i1(1));
q_data = regexprep(q_txt(q_i1(1)+5 : q_i2(1)-1), '[\r\n]+', ' ');
clear q_txt
q_chunks = strsplit(q_data, ';'); clear q_data
q_tok = regexp(q_chunks, '^\s*#(\d+)\s*=\s*(.*\S)\s*$', 'tokens', 'once'); clear q_chunks
q_tok = q_tok(~cellfun(@isempty, q_tok));
ids = cellfun(@(c) sscanf(c{1}, '%d'), q_tok);
N = max(ids);
body = cell(N, 1); body(ids) = cellfun(@(c) c{2}, q_tok, 'uni', 0); clear q_tok
typ = repmat({''}, N, 1);
q_tt = regexp(body(ids), '^([A-Z_0-9]+)', 'tokens', 'once');
q_emp = cellfun(@isempty, q_tt);
q_tv = repmat({'COMPLEX'}, numel(ids), 1);
q_tv(~q_emp) = cellfun(@(c) c{1}, q_tt(~q_emp), 'uni', 0);
typ(ids) = q_tv; clear q_tt q_tv q_emp
say('Parsed %d entities (%.1f s)\n', numel(ids), toc(q_t0));

%% 2. Units ----------------------------------------------------------------
unitScale = []; lengthUnit = '';
q_lu = body(ids(contains(body(ids), 'LENGTH_UNIT')));
for q_k = 1:numel(q_lu)
    q_m = regexp(q_lu{q_k}, 'SI_UNIT\s*\(\s*(\.[A-Z]+\.|\$)\s*,\s*\.METRE\.', 'tokens', 'once');
    q_sc = []; q_nm = '';
    if ~isempty(q_m)
        switch q_m{1}
            case '$',        q_sc = 1000;  q_nm = 'm';
            case '.MILLI.',  q_sc = 1;     q_nm = 'mm';
            case '.CENTI.',  q_sc = 10;    q_nm = 'cm';
            case '.DECI.',   q_sc = 100;   q_nm = 'dm';
            case '.MICRO.',  q_sc = 1e-3;  q_nm = 'um';
            case '.KILO.',   q_sc = 1e6;   q_nm = 'km';
        end
    elseif contains(q_lu{q_k}, 'INCH'), q_sc = 25.4;  q_nm = 'inch';
    elseif contains(q_lu{q_k}, 'FOOT'), q_sc = 304.8; q_nm = 'foot';
    end
    if isempty(q_sc), continue; end
    if isempty(unitScale), unitScale = q_sc; lengthUnit = q_nm;
    elseif q_sc ~= unitScale, warning('step_import:units', 'Mixed length units in file; using %s', lengthUnit);
    end
end
if isempty(unitScale), unitScale = 1; lengthUnit = 'mm (assumed)'; end
tolF = opts.chordTol / unitScale;              % chord tolerance in file units
say('Length unit: %s (x%g to mm)\n', lengthUnit, unitScale);

refsCache = cell(N, 1);
edgeCache = cell(N, 1);
bsCache   = cell(N, 1);
pdCircles = zeros(0, 7);
stats = struct('plane', 0, 'cylinder', 0, 'cone', 0, 'sphere', 0, 'torus', 0, 'bspline', 0, ...
               'fallback', 0, 'failed', 0, 'empty', 0, 'edgeFallback', 0);

%% 3. Product structure ----------------------------------------------------
ofType = @(nm) ids(strcmp(typ(ids), nm));
prodName = containers.Map('KeyType', 'double', 'ValueType', 'any');
for q_k = ofType('PRODUCT')
    q_s = regexp(body{q_k}, '^PRODUCT\s*\(\s*''((?:[^'']|'''')*)''', 'tokens', 'once');
    prodName(q_k) = decodeStepString(q_s{1});
end
pdf2prod = containers.Map('KeyType', 'double', 'ValueType', 'double');
for q_k = [ofType('PRODUCT_DEFINITION_FORMATION'), ofType('PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE')]
    q_r = refs(q_k); pdf2prod(q_k) = q_r(1);
end
pdName = containers.Map('KeyType', 'double', 'ValueType', 'any');
for q_k = ofType('PRODUCT_DEFINITION')
    q_r = refs(q_k); pdName(q_k) = prodName(pdf2prod(q_r(1)));
end
nauo = ofType('NEXT_ASSEMBLY_USAGE_OCCURRENCE');
nParent = zeros(size(nauo)); nChild = nParent;
for q_k = 1:numel(nauo), q_r = refs(nauo(q_k)); nParent(q_k) = q_r(1); nChild(q_k) = q_r(2); end
defToPDS = containers.Map('KeyType', 'double', 'ValueType', 'double');
for q_k = ofType('PRODUCT_DEFINITION_SHAPE'), q_r = refs(q_k); defToPDS(q_r(1)) = q_k; end
pdsToSR = containers.Map('KeyType', 'double', 'ValueType', 'double');
for q_k = ofType('SHAPE_DEFINITION_REPRESENTATION'), q_r = refs(q_k); pdsToSR(q_r(1)) = q_r(2); end
pdsToRR = containers.Map('KeyType', 'double', 'ValueType', 'double');
for q_k = ofType('CONTEXT_DEPENDENT_SHAPE_REPRESENTATION'), q_r = refs(q_k); pdsToRR(q_r(2)) = q_r(1); end
linked = containers.Map('KeyType', 'double', 'ValueType', 'any');
for q_k = ofType('SHAPE_REPRESENTATION_RELATIONSHIP')
    q_r = refs(q_k); addLink(q_r(1), q_r(2)); addLink(q_r(2), q_r(1));
end
allPD = cell2mat(keys(pdName));
if isempty(nauo)
    roots = allPD;                                   % single part file
else
    roots = setdiff(unique(nParent), unique(nChild));
end

occ = struct('name', {}, 'path', {}, 'depth', {}, 'isLeaf', {}, 'T', {}, 'pd', {});
for q_k = roots(:)', walk(q_k, eye(4), 0, pdName(q_k)); end
say('Assembly: %d occurrences, %d products (%.1f s)\n', numel(occ), numel(allPD), toc(q_t0));

%% 4. Tessellate every product definition that carries solid geometry ------
q_pds = unique([occ.pd]);
parts = struct('name', {}, 'V', {}, 'F', {}, 'circles', {});
pdToPart = containers.Map('KeyType', 'double', 'ValueType', 'double');
for q_k = 1:numel(q_pds)
    [q_X, q_F, q_C] = tessPD(q_pds(q_k));
    if isempty(q_F), continue; end
    parts(end+1) = struct('name', pdName(q_pds(q_k)), 'V', single(q_X * unitScale), 'F', uint32(q_F), ...
        'circles', [q_C(:,1:3) * unitScale, q_C(:,4:6), q_C(:,7) * unitScale]); %#ok<AGROW>
    pdToPart(q_pds(q_k)) = numel(parts);
    if mod(q_k, 20) == 0, say('  tessellated %d/%d products (%.0f s)\n', q_k, numel(q_pds), toc(q_t0)); end
end
for q_k = 1:numel(occ)
    occ(q_k).T(1:3, 4) = occ(q_k).T(1:3, 4) * unitScale;
    if isKey(pdToPart, occ(q_k).pd), occ(q_k).part = pdToPart(occ(q_k).pd); else, occ(q_k).part = 0; end
end
occ = rmfield(occ, 'pd');
cad = struct('source', stepFile, 'lengthUnit', lengthUnit, 'chordTol', opts.chordTol, ...
             'parts', parts, 'occ', occ, 'stats', stats);
say('Done: %d parts, %d triangles in total (%.1f s)\n', numel(parts), sum(arrayfun(@(p) size(p.F, 1), parts)), toc(q_t0));
say('Faces: plane %d, cylinder %d, cone %d, sphere %d, torus %d, bspline %d, fallback %d, failed %d\n', ...
    stats.plane, stats.cylinder, stats.cone, stats.sphere, stats.torus, stats.bspline, stats.fallback, stats.failed);

% =========================================================================
%  Nested helpers (share the entity tables above)
% =========================================================================
    function say(varargin)
        if opts.verbose, fprintf(varargin{:}); end
    end

    function r = refs(k)
        r = refsCache{k};
        if isempty(r)
            m = regexp(body{k}, '(?<=#)\d+', 'match');
            r = zeros(1, numel(m));
            for ii = 1:numel(m), r(ii) = sscanf(m{ii}, '%d'); end
            refsCache{k} = r;
        end
    end

    function addLink(a, b)
        if isKey(linked, a), linked(a) = [linked(a), b]; else, linked(a) = b; end
    end

    function v = vec3(k)
        s = regexp(body{k}, '\(\s*([^()]*)\)\s*\)\s*$', 'tokens', 'once');
        v = sscanf(strrep(s{1}, ',', ' '), '%f')';
    end

    function f = tailFlag(k)
        f = ~isempty(regexp(body{k}, '\.T\.\s*\)\s*$', 'once'));
    end

    function v = scal(k)
        s = body{k}; e = regexp(s, '#\d+', 'end');
        v = sscanf(regexprep(s(e(end)+1:end), '[(),]', ' '), '%f')';
    end

    function T = a2p(k)
        s = regexp(body{k}, 'AXIS2_PLACEMENT_3D\s*\(\s*''[^'']*''\s*,\s*(#\d+|\$)\s*,\s*(#\d+|\$)\s*,\s*(#\d+|\$)', 'tokens', 'once');
        p = vec3(sscanf(s{1}(2:end), '%d'));
        if s{2}(1) == '$', z = [0 0 1]; else, z = vec3(sscanf(s{2}(2:end), '%d')); end
        if s{3}(1) == '$'
            x = [1 0 0]; if abs(z * x') > 0.9, x = [0 1 0]; end
        else
            x = vec3(sscanf(s{3}(2:end), '%d'));
        end
        z = z / norm(z); x = x - (x * z') * z; x = x / norm(x); y = cross(z, x);
        T = [x' y' z' p'; 0 0 0 1];
    end

    function p = vtxPt(k)
        r = refs(k); p = vec3(r(1));
    end

    % ---------------------------------------------------------------- tree
    function walk(pd, T, depth, pathStr)
        kids = find(nParent == pd);
        occ(end+1) = struct('name', pdName(pd), 'path', pathStr, 'depth', depth, ...
                            'isLeaf', isempty(kids), 'T', T, 'pd', pd);
        for ii = kids(:)'
            walk(nChild(ii), T * relT(nauo(ii), nChild(ii)), depth + 1, [pathStr '/' pdName(nChild(ii))]);
        end
    end

    function Trel = relT(nu, childPD)
        Trel = eye(4);
        if ~isKey(defToPDS, nu) || ~isKey(pdsToRR, defToPDS(nu))
            warning('step_import:placement', 'No placement for NAUO #%d', nu); return
        end
        rr = pdsToRR(defToPDS(nu));
        s1 = regexp(body{rr}, 'REPRESENTATION_RELATIONSHIP\s*\(\s*''[^'']*''\s*,\s*''[^'']*''\s*,\s*#(\d+)\s*,\s*#(\d+)', 'tokens', 'once');
        s2 = regexp(body{rr}, 'WITH_TRANSFORMATION\s*\(\s*#(\d+)', 'tokens', 'once');
        rep1 = str2double(s1{1}); rep2 = str2double(s1{2});
        ri = refs(str2double(s2{1}));
        A1 = a2p(ri(1)); A2 = a2p(ri(2));
        childSR = NaN;
        if isKey(defToPDS, childPD) && isKey(pdsToSR, defToPDS(childPD)), childSR = pdsToSR(defToPDS(childPD)); end
        if rep2 == childSR && rep1 ~= childSR
            Trel = A1 / A2;
        else
            Trel = A2 / A1;           % rep_1 = child representation (usual convention)
        end
    end

    % ------------------------------------------------------------- solids
    function [X, F, Cc] = tessPD(pd)
        X = zeros(0, 3); F = zeros(0, 3); Cc = zeros(0, 7);
        if ~isKey(defToPDS, pd) || ~isKey(pdsToSR, defToPDS(pd)), return; end
        sr = pdsToSR(defToPDS(pd));
        reps = sr; if isKey(linked, sr), reps = [reps, linked(sr)]; end
        faces = [];
        for rr = reps
            for it = refs(rr)
                switch typ{it}
                    case 'MANIFOLD_SOLID_BREP'
                        r1 = refs(it); faces = [faces, shellFaces(r1(1))]; %#ok<AGROW>
                    case {'BREP_WITH_VOIDS', 'SHELL_BASED_SURFACE_MODEL'}
                        for sh = refs(it), faces = [faces, shellFaces(sh)]; end %#ok<AGROW>
                end
            end
        end
        faces = unique(faces, 'stable');
        pdCircles = zeros(0, 7);
        Xc = cell(numel(faces), 1); Fc = cell(numel(faces), 1); off = 0;
        for ii = 1:numel(faces)
            [Xf, Ff, kind] = tessFace(faces(ii));
            stats.(kind) = stats.(kind) + 1;
            Xc{ii} = Xf; Fc{ii} = Ff + off; off = off + size(Xf, 1);
        end
        X = vertcat(Xc{:}); F = vertcat(Fc{:});
        if ~isempty(pdCircles), Cc = unique(round(pdCircles, 9), 'rows'); end
    end

    function f = shellFaces(sh)
        if any(strcmp(typ{sh}, {'ORIENTED_CLOSED_SHELL', 'ORIENTED_OPEN_SHELL'}))
            r = refs(sh); sh = r(1);
        end
        if any(strcmp(typ{sh}, {'CLOSED_SHELL', 'OPEN_SHELL'})), f = refs(sh); else, f = []; end
    end

    % -------------------------------------------------------------- faces
    function [X, F, kind] = tessFace(fk)
        X = zeros(0, 3); F = zeros(0, 3); kind = 'empty';
        if ~strcmp(typ{fk}, 'ADVANCED_FACE') && ~strcmp(typ{fk}, 'FACE_SURFACE'), return; end
        r = refs(fk); sk = r(end); bnds = r(1:end-1);
        fs = tailFlag(fk);
        nb = numel(bnds); Ls = cell(nb, 1); isOut = false(nb, 1); dsg = ones(nb, 1);
        for ii = 1:nb
            rb = refs(bnds(ii));
            if ~strcmp(typ{rb(1)}, 'EDGE_LOOP'), continue; end
            Ls{ii} = loopPoints(rb(1));
            isOut(ii) = strcmp(typ{bnds(ii)}, 'FACE_OUTER_BOUND');
            dsg(ii) = (2 * tailFlag(bnds(ii)) - 1) * (2 * fs - 1);
        end
        keep = cellfun(@(p) size(p, 1) >= 2, Ls);
        Ls = Ls(keep); isOut = isOut(keep); dsg = dsg(keep);
        if isempty(Ls), return; end
        S = [];
        try, S = surfaceInfo(sk, vertcat(Ls{:})); catch, S = []; end %#ok<NOCOM>
        if ~isempty(S)
            try
                UVs = cellfun(S.toUV, Ls, 'uni', 0);
                [X, F] = triFace(Ls, UVs, isOut, dsg, S);
                kind = S.kind;
            catch
                X = zeros(0, 3);
            end
        end
        if isempty(X)
            try
                [X, F] = planarFallback(Ls, isOut); kind = 'fallback';
            catch
                X = zeros(0, 3); F = zeros(0, 3); kind = 'failed';
            end
        end
    end

    function P = loopPoints(lp)
        oes = refs(lp); P = zeros(0, 3);
        for ii = 1:numel(oes)
            ro = refs(oes(ii)); E = edgePoly(ro(end));
            if ~tailFlag(oes(ii)), E = flipud(E); end
            P = [P; E(1:end-1, :)]; %#ok<AGROW>
        end
    end

    % -------------------------------------------------------------- edges
    function E = edgePoly(e)
        E = edgeCache{e};
        if ~isempty(E), return; end
        r = refs(e); p1 = vtxPt(r(1)); p2 = vtxPt(r(2)); cu = r(3); sense = tailFlag(e);
        ct = typ{cu};
        if any(strcmp(ct, {'SURFACE_CURVE', 'SEAM_CURVE'})), rc = refs(cu); cu = rc(1); ct = typ{cu}; end
        switch ct
            case 'LINE'
                E = [p1; p2];
            case {'CIRCLE', 'ELLIPSE'}
                E = arcPoly(cu, p1, p2, sense, strcmp(ct, 'CIRCLE'));
            case {'B_SPLINE_CURVE_WITH_KNOTS', 'COMPLEX'}
                try
                    E = bsCurvePoly(cu, p1, p2, sense);
                catch
                    E = [p1; p2]; stats.edgeFallback = stats.edgeFallback + 1;
                end
            otherwise
                E = [p1; p2]; stats.edgeFallback = stats.edgeFallback + 1;
        end
        edgeCache{e} = E;
    end

    function E = arcPoly(cu, p1, p2, sense, isCircle)
        rc = refs(cu); T = a2p(rc(1)); sc = scal(cu);
        ra = sc(1); rb = ra; if ~isCircle, rb = sc(2); end
        c = T(1:3, 4)'; ex = T(1:3, 1)'; ey = T(1:3, 2)';
        th1 = atan2(((p1 - c) * ey') / rb, ((p1 - c) * ex') / ra);
        th2 = atan2(((p2 - c) * ey') / rb, ((p2 - c) * ex') / ra);
        full = norm(p1 - p2) <= 1e-9 * max(1, ra);
        if sense
            if full, sw = 2*pi; else, sw = mod(th2 - th1, 2*pi); end
        else
            if full, sw = -2*pi; else, sw = -mod(th1 - th2, 2*pi); end
        end
        dth = 2 * acos(max(-1, 1 - tolF / max(ra, rb)));
        dth = min(max(dth, 2*pi/72), pi/6);
        n = max(1, ceil(abs(sw) / dth));
        th = th1 + sw * (0:n)' / n;
        E = c + ra * cos(th) * ex + rb * sin(th) * ey;
        E(1, :) = p1; E(end, :) = p2;
        if isCircle, pdCircles(end+1, :) = [c, T(1:3, 3)', ra]; end
    end

    function B = bsCurve(cu)
        B = bsCache{cu};
        if ~isempty(B), return; end
        if strcmp(typ{cu}, 'COMPLEX')
            C = complexParts(body{cu});
            if ~isfield(C, 'B_SPLINE_CURVE'), error('step_import:curve', 'unsupported complex curve'); end
            a = C.B_SPLINE_CURVE; kk = C.B_SPLINE_CURVE_WITH_KNOTS;
            deg = a{1}; cp = a{2}; isClosed = strcmp(a{4}, '.T.'); mult = kk{1}; kn = kk{2};
            w = [];
            if isfield(C, 'RATIONAL_B_SPLINE_CURVE'), w = cellfun(@double, C.RATIONAL_B_SPLINE_CURVE{1}); w = w(:); end
        else
            A = parseArgs(body{cu}); a = A{2};
            deg = a{2}; cp = a{3}; isClosed = strcmp(a{5}, '.T.'); mult = a{7}; kn = a{8}; w = [];
        end
        P = zeros(numel(cp), 3);
        for ii = 1:numel(cp), P(ii, :) = vec3(double(cp{ii})); end
        U = repelem(cellfun(@double, kn), cellfun(@double, mult));
        B = struct('P', P, 'w', w, 'U', U(:)', 'p', deg, 'n', size(P, 1), 'closed', isClosed);
        if numel(B.U) ~= B.n + B.p + 1, error('step_import:knots', 'inconsistent knot vector'); end
        B.a = B.U(B.p + 1); B.b = B.U(B.n + 1);
        B.ts = linspace(B.a, B.b, max(64, 8 * B.n))';
        B.Cs = bsEvalCurve(B, B.ts);
        bsCache{cu} = B;
    end

    function E = bsCurvePoly(cu, p1, p2, sense)
        B = bsCurve(cu);
        if norm(p1 - p2) <= 1e-9 * max(1, norm(B.P(1, :)))
            t1 = B.a; t2 = B.b;
            if ~sense, [t1, t2] = deal(t2, t1); end
        else
            t1 = curveParam(B, p1); t2 = curveParam(B, p2);
        end
        frac = abs(t2 - t1) / max(B.b - B.a, eps);
        Lc = sum(vecnorm(diff(B.Cs), 2, 2)) * frac;
        n = min(max(ceil(Lc / (10 * tolF)), 4), 100);
        E = bsEvalCurve(B, linspace(t1, t2, n + 1)');
        E(1, :) = p1; E(end, :) = p2;
    end

    function t = curveParam(B, X)
        [~, i] = min(sum((B.Cs - X).^2, 2));
        lo = B.ts(max(i - 1, 1)); hi = B.ts(min(i + 1, numel(B.ts)));
        if hi > lo
            t = fminbnd(@(tt) sum((bsEvalCurve(B, tt) - X).^2), lo, hi, optimset('TolX', 1e-12 * max(1, B.b - B.a)));
        else
            t = lo;
        end
    end

    function B = bsSurf(sk)
        B = bsCache{sk};
        if ~isempty(B), return; end
        if strcmp(typ{sk}, 'COMPLEX')
            C = complexParts(body{sk});
            a = C.B_SPLINE_SURFACE; kk = C.B_SPLINE_SURFACE_WITH_KNOTS;
            du = a{1}; dv = a{2}; rows = a{3}; uc = strcmp(a{5}, '.T.'); vc = strcmp(a{6}, '.T.');
            um = kk{1}; vm = kk{2}; uk = kk{3}; vk = kk{4};
            W = [];
            if isfield(C, 'RATIONAL_B_SPLINE_SURFACE')
                wr = C.RATIONAL_B_SPLINE_SURFACE{1};
                W = cell2mat(cellfun(@(rw) cellfun(@double, rw), wr(:), 'uni', 0));
            end
        else
            A = parseArgs(body{sk}); a = A{2};
            du = a{2}; dv = a{3}; rows = a{4}; uc = strcmp(a{6}, '.T.'); vc = strcmp(a{7}, '.T.');
            um = a{9}; vm = a{10}; uk = a{11}; vk = a{12}; W = [];
        end
        nu = numel(rows); nv = numel(rows{1});
        P = zeros(nu * nv, 3);
        for ii = 1:nu
            for jj = 1:nv, P(ii + (jj - 1) * nu, :) = vec3(double(rows{ii}{jj})); end
        end
        if ~isempty(W), W = W(:); end
        U = repelem(cellfun(@double, uk), cellfun(@double, um));
        V = repelem(cellfun(@double, vk), cellfun(@double, vm));
        B = struct('P', P, 'W', W, 'U', U(:)', 'V', V(:)', 'pu', du, 'pv', dv, 'nu', nu, 'nv', nv, ...
                   'uClosed', uc, 'vClosed', vc, 'tolInv', 5 * tolF);
        if numel(B.U) ~= nu + du + 1 || numel(B.V) ~= nv + dv + 1
            error('step_import:knots', 'inconsistent surface knot vector');
        end
        B.u0 = B.U(du + 1); B.u1 = B.U(nu + 1); B.v0 = B.V(dv + 1); B.v1 = B.V(nv + 1);
        ngu = min(max(4 * nu, 16), 64); ngv = min(max(4 * nv, 16), 64);
        [gu, gv] = ndgrid(linspace(B.u0, B.u1, ngu), linspace(B.v0, B.v1, ngv));
        B.gu = gu(:); B.gv = gv(:); B.G = bsEvalSurf(B, B.gu, B.gv);
        Gr = reshape(B.G, ngu, ngv, 3);
        B.Lu = max(mean(sum(vecnorm(diff(Gr, 1, 1), 2, 3), 1)), 1e-6);
        B.Lv = max(mean(sum(vecnorm(diff(Gr, 1, 2), 2, 3), 2)), 1e-6);
        bsCache{sk} = B;
    end

    % ----------------------------------------------------------- surfaces
    function S = surfaceInfo(sk, Xall)
        st = typ{sk};
        S = struct('kind', '', 'toUV', [], 'toX', [], 'perU', 0, 'perV', 0, ...
                   'interior', false, 'h', inf, 'capLo', NaN, 'capHi', NaN);
        r = refs(sk);
        switch st
            case 'PLANE'
                T = a2p(r(1)); o = T(1:3, 4)'; R = T(1:3, 1:3);
                S.toUV = @(X) (X - o) * R(:, 1:2);
                S.toX  = @(UV) o + UV * R(:, 1:2)';
                S.kind = 'plane';
            case 'CYLINDRICAL_SURFACE'
                T = a2p(r(1)); o = T(1:3, 4)'; R = T(1:3, 1:3); rad = scal(sk);
                S.toUV = @(X) cylUV(X, o, R, rad);
                S.toX  = @(UV) o + rad * cos(UV(:, 1) / rad) * R(:, 1)' + rad * sin(UV(:, 1) / rad) * R(:, 2)' + UV(:, 2) * R(:, 3)';
                S.perU = 2 * pi * rad; S.kind = 'cylinder';
            case 'CONICAL_SURFACE'
                T = a2p(r(1)); o = T(1:3, 4)'; R = T(1:3, 1:3); sc = scal(sk); r0 = sc(1); ta = tan(sc(2));
                L = (Xall - o) * R; rs = max([r0, mean(hypot(L(:, 1), L(:, 2))), 1e-6]);
                S.toUV = @(X) cylUV(X, o, R, rs);
                S.toX  = @(UV) o + (r0 + UV(:, 2) * ta) .* (cos(UV(:, 1) / rs) * R(:, 1)' + sin(UV(:, 1) / rs) * R(:, 2)') + UV(:, 2) * R(:, 3)';
                S.perU = 2 * pi * rs; S.kind = 'cone';
                if abs(ta) > 1e-12, S.capLo = -r0 / ta; S.capHi = -r0 / ta; end
            case 'SPHERICAL_SURFACE'
                T = a2p(r(1)); o = T(1:3, 4)'; R = T(1:3, 1:3); rad = scal(sk);
                S.toUV = @(X) sphUV(X, o, R, rad);
                S.toX  = @(UV) o + rad * cos(UV(:, 2) / rad) .* (cos(UV(:, 1) / rad) * R(:, 1)' + sin(UV(:, 1) / rad) * R(:, 2)') + rad * sin(UV(:, 2) / rad) * R(:, 3)';
                S.perU = 2 * pi * rad; S.capLo = -pi / 2 * rad; S.capHi = pi / 2 * rad;
                S.interior = true; S.h = curvH(rad); S.kind = 'sphere';
            case 'TOROIDAL_SURFACE'
                T = a2p(r(1)); o = T(1:3, 4)'; R = T(1:3, 1:3); sc = scal(sk); Rm = sc(1); rm = sc(2);
                L = (Xall - o) * R; vv = atan2(L(:, 3), hypot(L(:, 1), L(:, 2)) - Rm);
                Rs = max([Rm + rm * mean(cos(vv)), 0.25 * rm, 1e-6]);
                S.toUV = @(X) torUV(X, o, R, Rm, rm, Rs);
                S.toX  = @(UV) o + (Rm + rm * cos(UV(:, 2) / rm)) .* (cos(UV(:, 1) / Rs) * R(:, 1)' + sin(UV(:, 1) / Rs) * R(:, 2)') + rm * sin(UV(:, 2) / rm) * R(:, 3)';
                S.perU = 2 * pi * Rs; S.perV = 2 * pi * rm;
                S.interior = true; S.h = curvH(rm); S.kind = 'torus';
            otherwise
                if strcmp(st, 'B_SPLINE_SURFACE_WITH_KNOTS') || (strcmp(st, 'COMPLEX') && contains(body{sk}, 'B_SPLINE_SURFACE'))
                    B = bsSurf(sk);
                    S.toUV = @(X) bsToUV(B, X);
                    S.toX  = @(UV) bsEvalSurf(B, B.u0 + UV(:, 1) / B.Lu * (B.u1 - B.u0), B.v0 + UV(:, 2) / B.Lv * (B.v1 - B.v0));
                    if B.uClosed, S.perU = B.Lu; end
                    if B.vClosed, S.perV = B.Lv; end
                    S.capLo = 0; S.capHi = B.Lv;
                    S.interior = true; S.h = min(max(sqrt(B.Lu * B.Lv) / 12, 5 * tolF), 40 * tolF);
                    S.kind = 'bspline';
                else
                    S = [];
                end
        end
    end

    function h = curvH(rad)
        h = min(max(2 * sqrt(2 * rad * tolF), 3 * tolF), 40 * tolF);
    end
end

% =========================================================================
%  Local functions (no shared state)
% =========================================================================
function s = decodeStepString(s)
s = strrep(s, '''''', '''');
[tk, sp] = regexp(s, '\\X2\\([0-9A-Fa-f]+)\\X0\\', 'tokens', 'split');
out = sp{1};
for q = 1:numel(tk)
    h = tk{q}{1}; out = [out char(hex2dec(reshape(h, 4, [])')') sp{q + 1}]; %#ok<AGROW>
end
s = out;
end

function out = parseArgs(s)
% Generic STEP parameter-list parser. Lists -> cell, #ref -> int32,
% numbers -> double, 'strings' -> char, .ENUM. -> char with dots,
% $ -> [], keywords -> char prefixed with '@'.
tk = regexp(s, ['''(?:[^'']|'''')*''|#\d+|\.[A-Z_][A-Z_0-9]*\.|' ...
                '[-+]?(?:\d+\.?\d*|\.\d+)(?:[Ee][-+]?\d+)?|\$|\*|\(|\)|[A-Z_][A-Z_0-9]*'], 'match');
stack = cell(1, 64); depth = 1; stack{1} = {};
for i = 1:numel(tk)
    t = tk{i}; c = t(1);
    if c == '('
        depth = depth + 1; stack{depth} = {};
    elseif c == ')'
        v = stack{depth}; depth = depth - 1; stack{depth}{end+1} = v;
    elseif c == '#'
        stack{depth}{end+1} = int32(sscanf(t(2:end), '%d'));
    elseif c == ''''
        stack{depth}{end+1} = strrep(t(2:end-1), '''''', '''');
    elseif c == '.' && numel(t) > 2 && isletter(t(2))
        stack{depth}{end+1} = t;
    elseif c == '$'
        stack{depth}{end+1} = [];
    elseif c == '*'
        stack{depth}{end+1} = '*';
    elseif isletter(c) || c == '_'
        stack{depth}{end+1} = ['@' t];
    else
        stack{depth}{end+1} = sscanf(t, '%f');
    end
end
out = stack{1};
end

function C = complexParts(s)
% '( A ( ) B ( args ) ... )'  ->  struct with one field per sub-entity
L = parseArgs(s); L = L{1};
C = struct();
for i = 1:numel(L) - 1
    if ischar(L{i}) && ~isempty(L{i}) && L{i}(1) == '@' && iscell(L{i + 1})
        C.(L{i}(2:end)) = L{i + 1};
    end
end
end

function [Nb, span] = basisFuns(U, p, n, t)
% Non-zero B-spline basis functions (NURBS Book A2.2), vectorised over t.
t = t(:);
t = min(max(t, U(p + 1)), U(n + 1));
span = sum(t >= U(1:n + 1), 2);
span = min(max(span, p + 1), n);
M = numel(t);
Nb = zeros(M, p + 1); Nb(:, 1) = 1;
left = zeros(M, p + 1); right = zeros(M, p + 1);
for j = 1:p
    left(:, j + 1)  = t - U(span + 1 - j)';
    right(:, j + 1) = U(span + j)' - t;
    saved = zeros(M, 1);
    for r = 0:j - 1
        den = right(:, r + 2) + left(:, j - r + 1);
        temp = Nb(:, r + 1) ./ den; temp(den == 0) = 0;
        Nb(:, r + 1) = saved + right(:, r + 2) .* temp;
        saved = left(:, j - r + 1) .* temp;
    end
    Nb(:, j + 1) = saved;
end
end

function C = bsEvalCurve(B, t)
[Nb, span] = basisFuns(B.U, B.p, B.n, t);
C = zeros(numel(span), 3); wsum = zeros(numel(span), 1);
for r = 0:B.p
    idx = span - B.p + r;
    if isempty(B.w)
        C = C + Nb(:, r + 1) .* B.P(idx, :);
    else
        cw = Nb(:, r + 1) .* B.w(idx);
        C = C + cw .* B.P(idx, :); wsum = wsum + cw;
    end
end
if ~isempty(B.w), C = C ./ wsum; end
end

function X = bsEvalSurf(B, u, v)
[Nu, su] = basisFuns(B.U, B.pu, B.nu, u);
[Nv, sv] = basisFuns(B.V, B.pv, B.nv, v);
M = numel(su); X = zeros(M, 3); wsum = zeros(M, 1);
for a = 0:B.pu
    iu = su - B.pu + a;
    for b = 0:B.pv
        iv = sv - B.pv + b;
        idx = iu + (iv - 1) * B.nu;
        cf = Nu(:, a + 1) .* Nv(:, b + 1);
        if ~isempty(B.W), cf = cf .* B.W(idx); wsum = wsum + cf; end
        X = X + cf .* B.P(idx, :);
    end
end
if ~isempty(B.W), X = X ./ wsum; end
end

function UV = bsToUV(B, X)
% Point inversion: nearest grid sample, then Gauss-Newton refinement.
D = sum(X.^2, 2) + sum(B.G.^2, 2)' - 2 * X * B.G';
[~, idx] = min(D, [], 2);
u = B.gu(idx); v = B.gv(idx);
hu = (B.u1 - B.u0) * 1e-6; hv = (B.v1 - B.v0) * 1e-6;
for it = 1:10
    S0 = bsEvalSurf(B, u, v);
    Su = (bsEvalSurf(B, u + hu, v) - bsEvalSurf(B, u - hu, v)) / (2 * hu);
    Sv = (bsEvalSurf(B, u, v + hv) - bsEvalSurf(B, u, v - hv)) / (2 * hv);
    r = X - S0;
    a11 = sum(Su .* Su, 2); a12 = sum(Su .* Sv, 2); a22 = sum(Sv .* Sv, 2);
    b1 = sum(Su .* r, 2); b2 = sum(Sv .* r, 2);
    dt = a11 .* a22 - a12.^2; ok = abs(dt) > 1e-30;
    du = zeros(size(u)); dv = du;
    du(ok) = (a22(ok) .* b1(ok) - a12(ok) .* b2(ok)) ./ dt(ok);
    dv(ok) = (a11(ok) .* b2(ok) - a12(ok) .* b1(ok)) ./ dt(ok);
    du = max(min(du, 0.2 * (B.u1 - B.u0)), -0.2 * (B.u1 - B.u0));
    dv = max(min(dv, 0.2 * (B.v1 - B.v0)), -0.2 * (B.v1 - B.v0));
    u = min(max(u + du, B.u0), B.u1); v = min(max(v + dv, B.v0), B.v1);
end
res = vecnorm(X - bsEvalSurf(B, u, v), 2, 2);
if median(res) > B.tolInv, error('step_import:inversion', 'point inversion failed'); end
UV = [(u - B.u0) / (B.u1 - B.u0) * B.Lu, (v - B.v0) / (B.v1 - B.v0) * B.Lv];
end

function UV = cylUV(X, o, R, rs)
L = (X - o) * R;
UV = [atan2(L(:, 2), L(:, 1)) * rs, L(:, 3)];
end

function UV = sphUV(X, o, R, rad)
L = (X - o) * R / rad;
u = atan2(L(:, 2), L(:, 1)); v = asin(max(-1, min(1, L(:, 3))));
pole = abs(L(:, 3)) > 1 - 1e-10;
if any(pole) && ~all(pole)
    good = find(~pole);
    for i = find(pole)'
        [~, j] = min(abs(good - i)); u(i) = u(good(j));
    end
end
UV = [u * rad, v * rad];
end

function UV = torUV(X, o, R, Rm, rm, Rs)
L = (X - o) * R;
u = atan2(L(:, 2), L(:, 1)); v = atan2(L(:, 3), hypot(L(:, 1), L(:, 2)) - Rm);
UV = [u * Rs, v * rm];
end

function [u, w] = unwrapLoop(u, per)
d = diff(u); d = d - per * round(d / per);
u = u(1) + [0; cumsum(d)];
dc = u(1) - u(end); dc = dc - per * round(dc / per);
w = per * round((u(end) - u(1) + dc) / per);
end

function Uc = chooseCut(holeUV, PU, default)
if isempty(holeUV), Uc = default; return; end
nb = 720; cov = false(1, nb);
for i = 1:numel(holeUV)
    q = holeUV{i}(:, 1); a = min(q); b = max(q);
    if b - a >= PU, cov(:) = true; break; end
    ia = floor(mod(a, PU) / PU * nb); ib = ceil(mod(a, PU) / PU * nb + (b - a) / PU * nb);
    cov(mod(ia:ib, nb) + 1) = true;
end
if all(cov), Uc = default; return; end
f2 = [~cov, ~cov]; best = 0; bestStart = 1; run = 0;
for k = 1:2 * nb
    if f2(k)
        run = run + 1;
        if run > best && run <= nb, best = run; bestStart = k - run + 1; end
    else
        run = 0;
    end
end
Uc = mod((bestStart - 1 + best / 2) / nb * PU, PU);
end

function [seg, segX] = cutLoop(UV, X, w, Uc, PU, S)
U = UV(:, 1); V = UV(:, 2);
if w < 0, U = flipud(U); V = flipud(V); X = flipud(X); w = -w; end
Ue = [U; U + w; U(1) + 2 * w]; Ve = [V; V; V(1)]; Xe = [X; X; X(1, :)];
k = ceil((Ue(1) - Uc) / PU); c1 = Uc + k * PU;
[j1, t1] = crossLevel(Ue, c1, 1);
[j2, t2] = crossLevel(Ue, c1 + PU, j1 + 1);
Ps = [c1,      Ve(j1) + t1 * (Ve(j1 + 1) - Ve(j1))];
Pe = [c1 + PU, Ve(j2) + t2 * (Ve(j2 + 1) - Ve(j2))];
mid = (j1 + 1):j2;
seg = [Ps; [Ue(mid), Ve(mid)]; Pe];
seg(:, 1) = seg(:, 1) - k * PU;
segX = [S.toX(seg(1, :)); Xe(mid, :); S.toX(seg(end, :))];
end

function [j, t] = crossLevel(Ue, c, js)
for j = js:numel(Ue) - 1
    a = Ue(j); b = Ue(j + 1);
    if a <= c && c <= b && b > a
        t = (c - a) / (b - a); return
    end
end
error('step_import:cut', 'level not crossed');
end

function [X, F] = triFace(Ls, UVs, isOut, dsg, S)
n = numel(Ls); wU = zeros(n, 1);
for i = 1:n
    if S.perU > 0, [UVs{i}(:, 1), wU(i)] = unwrapLoop(UVs{i}(:, 1), S.perU); end
    if S.perV > 0
        [UVs{i}(:, 2), wV] = unwrapLoop(UVs{i}(:, 2), S.perV);
        if wV ~= 0, error('step_import:vwrap', 'loop wraps in v'); end
    end
end
UVb = zeros(0, 2); Xb = zeros(0, 3);
wr = find(wU ~= 0);
if isempty(wr)
    if any(isOut)
        io = find(isOut, 1);
    else
        ar = cellfun(@(q) polyarea(q(:, 1), q(:, 2)), UVs); [~, io] = max(ar);
    end
    outer = UVs{io};
    pg = polyshape(outer(:, 1), outer(:, 2), 'KeepCollinearPoints', true);
    UVb = [UVb; outer]; Xb = [Xb; Ls{io}];
    for i = setdiff(1:n, io)
        q = UVs{i};
        if S.perU > 0, q(:, 1) = q(:, 1) + S.perU * round((mean(outer(:, 1)) - mean(q(:, 1))) / S.perU); end
        pg = subtract(pg, polyshape(q(:, 1), q(:, 2), 'KeepCollinearPoints', true), 'KeepCollinearPoints', true);
        UVb = [UVb; q]; Xb = [Xb; Ls{i}]; %#ok<AGROW>
    end
else
    PU = S.perU; holes = setdiff(1:n, wr);
    Uc = chooseCut(UVs(holes), PU, UVs{wr(1)}(1, 1));
    lo = {}; up = {};
    for i = wr(:)'
        [seg, segX] = cutLoop(UVs{i}, Ls{i}, wU(i), Uc, PU, S);
        if sign(wU(i)) * dsg(i) > 0, lo{end+1} = {seg, segX}; else, up{end+1} = {seg, segX}; end %#ok<AGROW>
    end
    if numel(lo) == 1 && numel(up) == 1
        poly = [lo{1}{1}; flipud(up{1}{1})]; polyX = [lo{1}{2}; flipud(up{1}{2})];
    elseif numel(lo) == 1 && isempty(up)
        if isnan(S.capHi), error('step_import:cap', 'no cap'); end
        c2 = [Uc + PU, S.capHi; Uc, S.capHi];
        poly = [lo{1}{1}; c2]; polyX = [lo{1}{2}; S.toX(c2)];
    elseif isempty(lo) && numel(up) == 1
        if isnan(S.capLo), error('step_import:cap', 'no cap'); end
        c2 = [Uc, S.capLo; Uc + PU, S.capLo];
        poly = [c2; flipud(up{1}{1})]; polyX = [S.toX(c2); flipud(up{1}{2})];
    else
        error('step_import:band', 'unsupported wrapping configuration');
    end
    pg = polyshape(poly(:, 1), poly(:, 2), 'KeepCollinearPoints', true);
    UVb = [UVb; poly]; Xb = [Xb; polyX];
    for i = holes(:)'
        q = UVs{i};
        q(:, 1) = q(:, 1) + PU * ceil((Uc - min(q(:, 1))) / PU);
        pg = subtract(pg, polyshape(q(:, 1), q(:, 2), 'KeepCollinearPoints', true), 'KeepCollinearPoints', true);
        UVb = [UVb; q]; Xb = [Xb; Ls{i}]; %#ok<AGROW>
    end
end
if pg.NumRegions == 0, error('step_import:empty', 'empty polygon'); end
if ~S.interior
    tr = triangulation(pg); P = tr.Points; F = tr.ConnectivityList;
else
    [P, C] = polyEdges(pg);
    G = interiorGrid(pg, P, S.h);
    dt = delaunayTriangulation([P; G], C);
    P = dt.Points; F = dt.ConnectivityList(isInterior(dt), :);
end
[tf, loc] = ismembertol(P, UVb, 1e-9, 'ByRows', true, 'DataScale', 1);
X = zeros(size(P, 1), 3);
X(tf, :) = Xb(loc(tf), :);
if any(~tf), X(~tf, :) = S.toX(P(~tf, :)); end
end

function [P, C] = polyEdges(pg)
V = pg.Vertices; br = [0; find(isnan(V(:, 1))); size(V, 1) + 1];
P = zeros(0, 2); C = zeros(0, 2);
for k = 1:numel(br) - 1
    q = V(br(k) + 1:br(k + 1) - 1, :); m = size(q, 1);
    if m < 3, continue; end
    base = size(P, 1); P = [P; q]; %#ok<AGROW>
    C = [C; base + [(1:m)', [2:m, 1]']]; %#ok<AGROW>
end
end

function G = interiorGrid(pg, P, h)
[xl, yl] = boundingbox(pg);
while (xl(2) - xl(1)) * (yl(2) - yl(1)) / h^2 > 2500, h = h * 1.25; end
gx = (xl(1) + h / 2):h:xl(2); gy = (yl(1) + h / 2):h:yl(2);
if isempty(gx) || isempty(gy), G = zeros(0, 2); return; end
[GX, GY] = meshgrid(gx, gy); G = [GX(:), GY(:)];
G = G(isinterior(pg, G(:, 1), G(:, 2)), :);
if ~isempty(G) && ~isempty(P)
    D = (G(:, 1) - P(:, 1)').^2 + (G(:, 2) - P(:, 2)').^2;
    G = G(min(D, [], 2) > (0.4 * h)^2, :);
end
end

function [X, F] = planarFallback(Ls, isOut)
A = vertcat(Ls{:}); c = mean(A, 1);
[~, ~, Vs] = svd(A - c, 'econ'); E2 = Vs(:, 1:2);
UVs = cellfun(@(q) (q - c) * E2, Ls, 'uni', 0);
if any(isOut)
    io = find(isOut, 1);
else
    ar = cellfun(@(q) polyarea(q(:, 1), q(:, 2)), UVs); [~, io] = max(ar);
end
pg = polyshape(UVs{io}(:, 1), UVs{io}(:, 2), 'KeepCollinearPoints', true);
for i = setdiff(1:numel(Ls), io)
    pg = subtract(pg, polyshape(UVs{i}(:, 1), UVs{i}(:, 2), 'KeepCollinearPoints', true), 'KeepCollinearPoints', true);
end
tr = triangulation(pg); P = tr.Points; F = tr.ConnectivityList;
[tf, loc] = ismembertol(P, vertcat(UVs{:}), 1e-9, 'ByRows', true, 'DataScale', 1);
X = c + P * E2'; X(tf, :) = A(loc(tf), :);
end
