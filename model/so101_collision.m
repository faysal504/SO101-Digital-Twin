function c = so101_collision(model, q, T)
%SO101_COLLISION  Coarse collision check for configuration q.
%
%   c = so101_collision(model, q)
%   c.table  true if any moving link reaches below the table plane (Z < 0)
%   c.base   true if the forearm, wrist or gripper enters the convex hull of the base
%   c.any    c.table || c.base
%   c.links  names of the links involved
%
%   Links are approximated by their convex hulls (conservative for the table
%   test, approximate for the base test).  A 1 mm margin is used.
if nargin < 3, T = so101_fk(model, q); end
margin = 1.0;
c = struct('table', false, 'base', false, 'any', false, 'links', {{}});
names = {model.links.name};
for i = 3:numel(model.links)                       % upper arm ... pinion vs table
    W = double(model.links(i).hull) * T{i}(1:3, 1:3)' + T{i}(1:3, 4)';
    if min(W(:, 3)) < model.zTable - margin
        c.table = true; c.links{end+1} = names{i};
    end
end
A = model.baseHull.A; b = model.baseHull.b;
Hb = double(model.links(1).hull); lo = min(Hb, [], 1); hi = max(Hb, [], 1);
for i = 4:numel(model.links)                       % lower arm ... pinion vs base
    W = double(model.links(i).hull) * T{i}(1:3, 1:3)' + T{i}(1:3, 4)';
    W = W(all(W >= lo & W <= hi, 2), :);           % quick bounding-box pre-test
    if isempty(W), continue; end
    inside = all(W * A' <= b' - margin, 2);
    if any(inside)
        c.base = true; c.links{end+1} = names{i};
    end
end
c.links = unique(c.links, 'stable');
c.any = c.table || c.base;
end
