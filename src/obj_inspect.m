function [obj_descriptor, dbg] = obj_inspect(image,descriptorFilename,varargin)

P = default_params();
if nargin >= 3 && isstruct(varargin{1})
    P = merge_params(P, varargin{1});
end

[rgb, hsv] = preprocess(image);
[imgH, imgW, ~] = size(rgb);

[markersPx, markerMask] = detect_markers(hsv, P);

Hw = fit_homography(markersPx, P.markerWorld);
pxPerCm = mean([norm(markersPx(2,:)-markersPx(1,:)), ...
                norm(markersPx(3,:)-markersPx(4,:))]) / P.markerDX;

[axesInfo, whiteMask] = detect_axes(hsv, markerMask, Hw, P);
toFrame = @(px) world_to_frame(apply_homography(Hw, px), axesInfo);

alpha = P.parallaxGain * pxPerCm;
ppFrame = toFrame([imgW imgH] / 2 + 0.5);

[blobs, colourMasks] = segment_parts(hsv, markerMask, pxPerCm, P);

parts = struct('label', {}, 'X', {}, 'Y', {}, 'angle', {}, 'colour', {}, ...
               'cost', {}, 'theta', {}, 'center', {}, 'polyFrame', {}, ...
               'cellsFrame', {}, 'ext', {}, 'dimsLocal', {}, ...
               'pixelIdx', {}, 'area', {});
toPartFrame = @(idx) parallax_fix(toFrame(idx_to_xy(idx, imgH)), ppFrame, alpha);
for b = 1:numel(blobs)
    area = numel(blobs(b).pixelIdx) / pxPerCm^2;
    if area < P.minAreaFrac * P.partArea
        continue;
    end
    thetaEdge = edge_orientation(hsv(:,:,2), blobs(b).pixelIdx, toFrame, P);
    pieces = {blobs(b).pixelIdx};
    if area > P.maxAreaFrac * P.partArea
        pieces = split_by_cells(blobs(b), thetaEdge, toPartFrame, imgH, P);
    end
    for j = 1:numel(pieces)
        th = thetaEdge;
        if numel(pieces) > 1
            th = edge_orientation(hsv(:,:,2), pieces{j}, toFrame, P);
        end
        p = fit_part(toPartFrame(pieces{j}), blobs(b).colour, P, th);
        p.pixelIdx = pieces{j};
        p.area = numel(pieces{j}) / pxPerCm^2;
        parts(end+1) = p;
    end
end

obj_descriptor = build_descriptor(parts, P);

if nargout > 1
    dbg = struct('params', P, 'markersPx', markersPx, 'H', Hw, ...
        'pxPerCm', pxPerCm, 'axes', axesInfo, 'markerMask', markerMask, ...
        'whiteMask', whiteMask, 'colourMasks', colourMasks, ...
        'blobs', blobs, 'parts', parts);
end

if isempty(descriptorFilename)
    return;
end

writecell(obj_descriptor,descriptorFilename);
end

function P = default_params()
P.markerDX    = 100;
P.markerDY    = 50;
P.markerWorld = [-50 25; 50 25; 50 -25; -50 -25];
P.cell        = 1.5;
P.partArea    = 4 * P.cell^2;

P.markerV        = 0.80;
P.markerMinArea  = 5e-5;
P.markerMaxArea  = 4e-3;
P.markerMinCirc  = 0.65;

P.whiteV       = 0.78;
P.whiteS       = 0.30;
P.axisMaxTilt  = 20;
P.axisAngStep  = 0.25;
P.axisBin      = 0.25;
P.axisInlier   = 1.0;
P.stripeWidth  = 1.0;
P.axisMinInliers = 300;

P.minChromaWeak   = 0.12;
P.minChromaStrong = 0.25;
P.hueRed      = [0.92 0.05];
P.hueYellow   = [0.05 0.21];
P.hueGreen    = [0.24 0.52];
P.closeCm     = 0.20;
P.openCm      = 0.10;
P.minAreaFrac = 0.45;
P.maxAreaFrac = 2.00;
P.minHoleCm2  = 0.25;
P.borderMargin = 2;

P.colourPenalty = 1.5;
P.dimWeight     = 1.0;
P.edgeBlurCm    = 0.2;
P.parallaxGain  = 0.027 / 16.8;
P.edgeMinCoherence = 0.2;
P.angleCoarse   = 1.0;
P.angleFine     = 0.05;
P.posDecimals   = 1;
P.angDecimals   = 1;

P.labels    = {'I', 'L', 'Q', 'S', 'T'};
P.colours   = {'green', 'green', 'red', 'yellow', 'yellow'};
P.templates = { [1 1 1 1], ...
                [1 1 1; 1 0 0], ...
                [1 1; 1 1], ...
                [1 1 0; 0 1 1], ...
                [1 1 1; 0 1 0] };
end

function P = merge_params(P, user)
f = fieldnames(user);
for i = 1:numel(f)
    P.(f{i}) = user.(f{i});
end
end

function [rgb, hsv] = preprocess(image)
rgb = double(image);
if isinteger(image)
    rgb = rgb / double(intmax(class(image)));
elseif max(rgb(:)) > 1
    rgb = rgb / 255;
end
if size(rgb, 3) == 1
    rgb = repmat(rgb, [1 1 3]);
end
rgb = rgb(:, :, 1:3);
hsv = rgb2hsv(rgb);
end

function [markersPx, markerMask] = detect_markers(hsv, P)
[imgH, imgW, ~] = size(hsv);
nPix = imgH * imgW;
V = hsv(:, :, 3);
for relax = 0:3
    thrV = P.markerV - 0.08 * relax;
    minCirc = P.markerMinCirc - 0.05 * relax;
    bright = imfill(V > thrV, 'holes');
    [L, n] = bwlabel(bright, 8);
    stats = regionprops(L, 'Area', 'PixelIdxList');
    cand = zeros(0, 3);
    for i = 1:n
        a = stats(i).Area;
        if a < P.markerMinArea*nPix || a > P.markerMaxArea*nPix, continue; end
        [r, c] = ind2sub([imgH imgW], stats(i).PixelIdxList);
        ctr = [mean(c) mean(r)];
        rmax = max(hypot(c - ctr(1), r - ctr(2))) + 0.5;
        if a / (pi * rmax^2) < minCirc, continue; end
        cand(end+1, :) = [ctr a];
    end
    if size(cand, 1) >= 4, break; end
end
if size(cand, 1) < 4
    error('obj_inspect:markers', ...
          'Only %d scale marker candidates found (4 needed).', size(cand,1));
end

corners = [1 1; imgW 1; imgW imgH; 1 imgH];
markersPx = zeros(4, 2);
used = false(size(cand, 1), 1);
for k = 1:4
    d = hypot(cand(:,1) - corners(k,1), cand(:,2) - corners(k,2));
    d(used) = inf;
    [~, j] = min(d);
    used(j) = true;
    markersPx(k, :) = cand(j, 1:2);
end

markerMask = false(imgH, imgW);
for k = 1:4
    d = hypot(cand(:,1) - markersPx(k,1), cand(:,2) - markersPx(k,2));
    [~, j] = min(d);
    rad = sqrt(cand(j,3) / pi) * 1.8 + 3;
    [xx, yy] = meshgrid(1:imgW, 1:imgH);
    markerMask = markerMask | hypot(xx - markersPx(k,1), yy - markersPx(k,2)) <= rad;
end
end

function H = fit_homography(src, dst)
[sn, Ts] = normalise_points(src);
[dn, Td] = normalise_points(dst);
n = size(src, 1);
A = zeros(2*n, 9);
for i = 1:n
    x = sn(i,1); y = sn(i,2); u = dn(i,1); v = dn(i,2);
    A(2*i-1, :) = [-x -y -1  0  0  0  u*x u*y u];
    A(2*i,   :) = [ 0  0  0 -x -y -1  v*x v*y v];
end
[~, ~, Vs] = svd(A);
Hn = reshape(Vs(:, end), 3, 3)';
H = Td \ Hn * Ts;
H = H / H(3, 3);
end

function [pn, T] = normalise_points(p)
c = mean(p, 1);
s = sqrt(2) / mean(hypot(p(:,1) - c(1), p(:,2) - c(2)));
T = [s 0 -s*c(1); 0 s -s*c(2); 0 0 1];
pn = (T * [p ones(size(p,1),1)]')';
pn = pn(:, 1:2);
end

function q = apply_homography(H, p)
ph = H * [p ones(size(p,1),1)]';
q = (ph(1:2, :) ./ ph([3 3], :))';
end

function [ax, whiteMask] = detect_axes(hsv, markerMask, H, P)
S = hsv(:, :, 2); V = hsv(:, :, 3);
whiteMask = V > P.whiteV & S < P.whiteS & ~markerMask;
whiteMask = bwareaopen(whiteMask, 200);

[r, c] = find(whiteMask);
step = max(1, floor(numel(r) / 60000));
r = r(1:step:end); c = c(1:step:end);
pw = apply_homography(H, [c r]);

ax.xLine = find_stripe(pw, 0,  P);
ax.yLine = find_stripe(pw, 90, P);
ax.fallback = false;
if min(ax.xLine.nInliers, ax.yLine.nInliers) < P.axisMinInliers
    ax.xLine = struct('pt', [0 0], 'dir', [1 0], 'nInliers', 0);
    ax.yLine = struct('pt', [0 0], 'dir', [0 1], 'nInliers', 0);
    ax.fallback = true;
end

dx = ax.xLine.dir; if dx(1) < 0, dx = -dx; end
dy = ax.yLine.dir; if dy(2) < 0, dy = -dy; end
ax.xLine.dir = dx; ax.yLine.dir = dy;

A = [dx(:) -dy(:)];
t = A \ (ax.yLine.pt(:) - ax.xLine.pt(:));
ax.origin = ax.xLine.pt + t(1) * dx;

ax.u = dx;
ax.v = [-dx(2) dx(1)];
ax.xAngleDeg   = atan2d(dx(2), dx(1));
ax.skewDeg     = acosd(abs(dx * dy')) - 90;
end

function line = find_stripe(pw, nominalDeg, P)
angs = (nominalDeg - P.axisMaxTilt):P.axisAngStep:(nominalDeg + P.axisMaxTilt);
best = -inf; bestAng = nominalDeg; bestOff = 0;
edges = -60:P.axisBin:60;
w = ones(1, max(1, round(P.stripeWidth / P.axisBin)));
for a = angs
    nrm = [-sind(a) cosd(a)];
    d = pw * nrm';
    bin = floor((d - edges(1)) / P.axisBin) + 1;
    ok = bin >= 1 & bin <= numel(edges);
    h = accumarray(bin(ok), 1, [numel(edges) 1])';
    h = conv(h, w, 'same');
    [m, k] = max(h);
    if m > best
        best = m; bestAng = a; bestOff = edges(k) + P.axisBin/2;
    end
end
nrm = [-sind(bestAng) cosd(bestAng)];
pt = bestOff * nrm;
dirv = [cosd(bestAng) sind(bestAng)];
tol = [3 1.5 P.axisInlier P.axisInlier];
for it = 1:numel(tol)
    res = (pw - pt) * nrm';
    in = abs(res) < tol(it);
    q = pw(in, :);
    if size(q, 1) < 2, break; end
    pt = mean(q, 1);
    [~, ~, Vs] = svd(q - pt, 0);
    dirv = Vs(:, 1)';
    nrm = [-dirv(2) dirv(1)];
end
line.pt = pt;
line.dir = dirv / norm(dirv);
line.nInliers = sum(in);
if isempty(q) || size(q, 1) < 2
    line.pt = [0 0]; line.dir = [cosd(nominalDeg) sind(nominalDeg)];
    line.nInliers = 0;
end
end

function f = world_to_frame(pw, ax)
d = pw - ax.origin;
f = [d * ax.u', d * ax.v'];
end

function xy = idx_to_xy(idx, imgH)
xy = [floor((idx(:) - 1) / imgH) + 1, mod(idx(:) - 1, imgH) + 1];
end

function f = parallax_fix(f, pp, alpha)
f = pp + (f - pp) / (1 + alpha / 2);
end

function [blobs, masks] = segment_parts(hsv, markerMask, pxPerCm, P)
[imgH, imgW, ~] = size(hsv);
Hh = hsv(:, :, 1); S = hsv(:, :, 2); V = hsv(:, :, 3);
C = S .* V;
weak   = C > P.minChromaWeak & ~markerMask;
strong = C > P.minChromaStrong & weak;
hueIn = struct( ...
    'red',    Hh >= P.hueRed(1) | Hh < P.hueRed(2), ...
    'yellow', Hh >= P.hueYellow(1) & Hh < P.hueYellow(2), ...
    'green',  Hh >= P.hueGreen(1)  & Hh < P.hueGreen(2));

rClose = max(1, round(P.closeCm * pxPerCm));
rOpen  = max(1, round(P.openCm  * pxPerCm));
minPix = round(P.minAreaFrac * P.partArea * pxPerCm^2 * 0.5);

blobs = struct('pixelIdx', {}, 'holeIdx', {}, 'colour', {});
names = {'red', 'yellow', 'green'};
for k = 1:numel(names)
    w = weak & hueIn.(names{k});
    m = imreconstruct(strong & w, w, 8);
    masks.(names{k}) = m;
    closed = imclose(m, strel('disk', rClose, 0));
    m = imfill(closed, 'holes');
    m = imopen(m, strel('disk', rOpen, 0));
    m = bwareaopen(m, minPix);
    holes = imopen(m & ~(strong & hueIn.(names{k})), strel('disk', 2, 0));
    masks.([names{k} 'Filled']) = m;
    [L, n] = bwlabel(m, 8);
    st = regionprops(L, 'PixelIdxList', 'BoundingBox');
    for i = 1:n
        bb = st(i).BoundingBox;
        if bb(1) < P.borderMargin || bb(2) < P.borderMargin || ...
           bb(1) + bb(3) > imgW - P.borderMargin || ...
           bb(2) + bb(4) > imgH - P.borderMargin
            continue;
        end
        idx = st(i).PixelIdxList;
        blobs(end+1) = struct('pixelIdx', idx, 'holeIdx', idx(holes(idx)), ...
                              'colour', names{k});
    end
end
end

function pieces = split_by_cells(blob, theta, toPartFrame, imgH, P)
pieces = {blob.pixelIdx};
if isnan(theta) || isempty(blob.holeIdx), return; end
R = [cosd(theta) -sind(theta); sind(theta) cosd(theta)];

hm = false(imgH, ceil(max(blob.pixelIdx) / imgH));
hm(blob.holeIdx) = true;
[Lh, nh] = bwlabel(hm, 4);
H = zeros(0, 7);
for i = 1:nh
    q = toPartFrame(find(Lh == i)) * R;
    if size(q, 1) < 5, continue; end
    k = convhull(q(:, 1), q(:, 2));
    ar = polyarea(q(k, 1), q(k, 2));
    if ar < P.minHoleCm2 || ar > P.cell^2, continue; end
    H(end+1, :) = [mean(q, 1) min(q, [], 1) max(q, [], 1) ar];
end
nPart = round(size(H, 1) / 4);
if nPart < 2, return; end
[~, order] = sort(H(:, 7), 'descend');
H = H(order(1:min(end, 4 * nPart)), :);
if size(H, 1) ~= 4 * nPart, return; end

allowed = find(strcmp(P.colours, blob.colour));
sols = enumerate_partitions(H(:, 1:2), 1:size(H, 1), allowed, P);
if isempty(sols), return; end
best = 1; bestScore = -inf;
for k = 1:numel(sols)
    sc = cut_wall_score(H, sols{k}, P);
    if sc > bestScore, bestScore = sc; best = k; end
end
owner = sols{best};

q = toPartFrame(blob.pixelIdx) * R;
lab = zeros(size(q, 1), 1);
for s = 1:5000:size(q, 1)
    e = min(size(q, 1), s + 4999);
    d = (q(s:e, 1) - H(:, 1)').^2 + (q(s:e, 2) - H(:, 2)').^2;
    [~, j] = min(d, [], 2);
    lab(s:e) = owner(j);
end
pieces = cell(1, nPart);
for k = 1:nPart
    pieces{k} = blob.pixelIdx(lab == k);
end
end

function sc = cut_wall_score(H, owner, P)
sc = 0; n = 0;
for a = 1:size(H, 1)
    for b = 1:size(H, 1)
        if owner(a) == owner(b), continue; end
        d = H(b, 1:2) - H(a, 1:2);
        for ax = 1:2
            o = 3 - ax;
            if d(ax) > 0.6 * P.cell && d(ax) < 1.6 * P.cell && abs(d(o)) < 0.6 * P.cell
                sc = sc + H(b, 2 + ax) - H(a, 4 + ax);
                n = n + 1;
            end
        end
    end
end
if n > 0, sc = sc / n; end
end

function out = enumerate_partitions(ctr, remaining, allowed, P)
out = {};
if isempty(remaining), out = {zeros(size(ctr, 1), 1)}; return; end
first = remaining(1);
rest = remaining(2:end);
if numel(rest) < 3, return; end
combos = nchoosek(rest, 3);
for c = 1:size(combos, 1)
    grp = [first combos(c, :)];
    if ~is_allowed_tetromino(ctr(grp, :), allowed, P), continue; end
    sub = enumerate_partitions(ctr, setdiff(rest, combos(c, :)), allowed, P);
    for s = 1:numel(sub)
        o = sub{s};
        o(o > 0) = o(o > 0) + 1;
        o(grp) = 1;
        out{end+1} = o;
        if numel(out) > 200, return; end
    end
end
end

function ok = is_allowed_tetromino(ctr, allowed, P)
rel = (ctr - ctr(1, :)) / P.cell;
cells = round(rel);
ok = false;
if any(abs(rel(:) - cells(:)) > 0.3) || size(unique(cells, 'rows'), 1) < 4
    return;
end
cells = cells - min(cells, [], 1);
M = zeros(max(cells(:, 2)) + 1, max(cells(:, 1)) + 1);
M(sub2ind(size(M), cells(:, 2) + 1, cells(:, 1) + 1)) = 1;
ok = false;
for c = allowed(:)'
    for k = 0:3
        T = rot_template(P.templates{c}, k);
        if isequal(size(T), size(M)) && isequal(T, M), ok = true; return; end
    end
end
end

function p = fit_part(pts, colour, P, thetaEdge)
if nargin >= 4 && ~isnan(thetaEdge)
    theta = thetaEdge;
else
    theta = min_area_rect_angle(pts, P);
end
R = [cosd(theta) -sind(theta); sind(theta) cosd(theta)];
loc = pts * R;
lo = min(loc, [], 1); hi = max(loc, [], 1);
ctrLoc = (lo + hi) / 2;
ext = hi - lo;

cands = [];
for c = 1:numel(P.templates)
    for k = 0:3
        T = rot_template(P.templates{c}, k);
        [ny, nx] = size(T);
        occ = occupancy(loc, lo, ext, nx, ny);
        cellErr = sum(abs(occ(:) - T(:)));
        dimErr  = abs(ext(1) - nx * P.cell - P.edgeBlurCm) + ...
                  abs(ext(2) - ny * P.cell - P.edgeBlurCm);
        cost = cellErr + P.dimWeight * dimErr + ...
               P.colourPenalty * ~strcmp(P.colours{c}, colour);
        cands(end+1, :) = [c k cost];
    end
end
[~, i] = min(cands(:, 3));
cls = cands(i, 1);
same = cands(cands(:,1) == cls & abs(cands(:,3) - cands(i,3)) < 1e-6, 2);
angs = wrap180(theta + 90 * same);
[~, j] = min(abs(angs) + 1e-9 * (angs < 0));
ang = angs(j);

T0 = P.templates{cls};
W = size(T0, 2) * P.cell; Hh = size(T0, 1) * P.cell;
Ra = [cosd(ang) -sind(ang); sind(ang) cosd(ang)];
ctr = (R * ctrLoc')';
origin = ctr + (Ra * [-W/2; -Hh/2])';
poly = (Ra * [-W/2 W/2 W/2 -W/2; -Hh/2 -Hh/2 Hh/2 Hh/2])' + ctr;

Tk = rot_template(P.templates{cls}, cands(i, 2));
p = struct( ...
    'label',      P.labels{cls}, ...
    'X',          origin(1), ...
    'Y',          origin(2), ...
    'angle',      ang, ...
    'colour',     colour, ...
    'cost',       cands(i, 3), ...
    'theta',      theta, ...
    'center',     ctr, ...
    'polyFrame',  poly, ...
    'cellsFrame', cell_outline(T0, Ra, origin, P.cell), ...
    'ext',        ext, ...
    'dimsLocal',  [size(Tk, 2) size(Tk, 1)] * P.cell, ...
    'pixelIdx',   [], ...
    'area',       0);
end

function theta = edge_orientation(S, pixelIdx, toFrame, P)
[imgH, imgW] = size(S);
[r, c] = ind2sub([imgH imgW], pixelIdx);
pad = 4;
r0 = max(1, min(r) - pad); r1 = min(imgH, max(r) + pad);
c0 = max(1, min(c) - pad); c1 = min(imgW, max(c) + pad);
crop = S(r0:r1, c0:c1);
mask = false(size(crop));
mask(sub2ind(size(crop), r - r0 + 1, c - c0 + 1)) = true;
mask = imdilate(mask, strel('disk', pad, 0));
g = [1 2 1] / 4;
crop = conv2(g, g, crop, 'same');
kx = [-1 0 1; -2 0 2; -1 0 1] / 8;
gx = conv2(crop, kx, 'same');
gy = conv2(crop, kx', 'same');
inner = false(size(crop)); inner(2:end-1, 2:end-1) = true;
sel = mask & inner;
gx = gx(sel); gy = gy(sel);
w = gx.^2 + gy.^2;
if sum(w) <= 0, theta = NaN; return; end
ctr = [mean(c) mean(r)];
f0 = toFrame(ctr);
J = [toFrame(ctr + [1 0]) - f0; toFrame(ctr + [0 1]) - f0]';
t = J * [-gy'; gx'];
phi = atan2(t(2,:), t(1,:));
z = sum(w' .* exp(4i * phi));
if abs(z) / sum(w) < P.edgeMinCoherence
    theta = NaN;
    return;
end
theta = mod(angle(z) / 4 * 180 / pi, 90);
end

function theta = min_area_rect_angle(pts, P)
k = convhull(pts(:,1), pts(:,2));
h = pts(k, :);
f = @(a) prod(max(h * [cosd(a) -sind(a); sind(a) cosd(a)]) - ...
              min(h * [cosd(a) -sind(a); sind(a) cosd(a)]));
coarse = 0:P.angleCoarse:(90 - P.angleCoarse);
areas = arrayfun(f, coarse);
[~, i] = min(areas);
fine = coarse(i) + (-P.angleCoarse:P.angleFine:P.angleCoarse);
areas = arrayfun(f, fine);
[~, i] = min(areas);
theta = mod(fine(i), 90);
end

function occ = occupancy(loc, lo, ext, nx, ny)
ix = min(nx, max(1, floor((loc(:,1) - lo(1)) / max(ext(1), eps) * nx) + 1));
iy = min(ny, max(1, floor((loc(:,2) - lo(2)) / max(ext(2), eps) * ny) + 1));
cnt = accumarray([iy ix], 1, [ny nx]);
full = numel(ix) / max(1, nnz(cnt > 0.5 * max(cnt(:))));
occ = min(1, cnt / max(full, 1));
end

function T = rot_template(T, k)
T = flipud(rot90(flipud(T), k));
end

function a = wrap180(a)
a = mod(a + 180, 360) - 180;
a(a == -180) = 180;
end

function poly = cell_outline(T, Ra, origin, cellSz)
[iy, ix] = find(T);
sq = [0 1 1 0 0; 0 0 1 1 0];
poly = zeros(0, 2);
for k = 1:numel(ix)
    xy = [(ix(k) - 1 + sq(1,:)); (iy(k) - 1 + sq(2,:))] * cellSz;
    poly = [poly; (Ra * xy)' + origin; NaN NaN];
end
end

function D = build_descriptor(parts, P)
n = numel(parts);
D = cell(n + 1, 4);
D(1, :) = {n, 0, 0, 0};
if n == 0, return; end
labels = {parts.label};
X = [parts.X]; Y = [parts.Y];
keys = zeros(n, 1);
for i = 1:n
    keys(i) = find(strcmp(P.labels, labels{i}));
end
[~, order] = sortrows([keys(:) X(:) Y(:)]);
for r = 1:n
    p = parts(order(r));
    D(r + 1, :) = {p.label, round_to(p.X, P.posDecimals), ...
                   round_to(p.Y, P.posDecimals), round_to(p.angle, P.angDecimals)};
end
end

function y = round_to(x, d)
y = round(x * 10^d) / 10^d;
if y == 0, y = 0; end
end
