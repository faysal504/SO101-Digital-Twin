function cad_preview(cad, outPng, viewDir, onlyGroups)
%CAD_PREVIEW  Render an imported STEP assembly (one colour per top-level component).
%   cad_preview(cad, 'preview.png', [az el])   or a 3-element view vector
%   cad_preview(..., onlyGroups)   cell array of top-level component names to draw
if nargin < 3 || isempty(viewDir), viewDir = [-35 25]; end
grp = cell(numel(cad.occ), 1);
for k = 1:numel(cad.occ)
    p = strsplit(cad.occ(k).path, '/'); grp{k} = p{min(2, end)};
end
[ug, ~, gi] = unique(grp);
cols = [0.80 0.80 0.82; 0.95 0.55 0.15; 0.20 0.50 0.85; 0.35 0.70 0.30; 0.60 0.35 0.75; ...
        0.95 0.80 0.20; 0.20 0.20 0.22; 0.85 0.30 0.30; 0.30 0.75 0.80; 0.55 0.45 0.35];
f = figure('Visible', 'off', 'Position', [0 0 1400 1000], 'Color', 'w');
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for g = 1:numel(ug)
    if nargin >= 4 && ~any(strcmp(ug{g}, onlyGroups)), continue; end
    idx = find(gi == g & [cad.occ.part]' > 0);
    Vc = cell(numel(idx), 1); Fc = cell(numel(idx), 1); off = 0;
    for j = 1:numel(idx)
        P = cad.parts(cad.occ(idx(j)).part); T = cad.occ(idx(j)).T;
        Vc{j} = double(P.V) * T(1:3, 1:3)' + T(1:3, 4)';
        Fc{j} = double(P.F) + off; off = off + size(P.V, 1);
    end
    V = vertcat(Vc{:}); F = vertcat(Fc{:});
    if isempty(F), continue; end
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', cols(mod(g - 1, size(cols, 1)) + 1, :), ...
        'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'BackFaceLighting', 'lit', ...
        'AmbientStrength', 0.35, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.15);
end
view(ax, viewDir);
camlight(ax, 'headlight'); light(ax, 'Position', [1 -1 2], 'Style', 'infinite');
exportgraphics(f, outPng, 'Resolution', 110);
close(f);
end
