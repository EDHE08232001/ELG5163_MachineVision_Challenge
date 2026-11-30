function [obj_descriptor, dbg] = obj_inspect(image,descriptorFilename,varargin)
%{
ELG 5163 Machine Vision Challenge, 2026
Develop your "black box" solution below to process a preloaded input image and generate a text-based scene contents descriptor

note: this function script must not load any image but only use the image passed as 1st argument to the function call

inputs:
    - image: raw RGB input image preloaded into "image" array before running this script
	- descriptorFilename: output filename in the format 'im01.dat'

output:
    - obj_descriptor: an array with n+1 rows and 4 columns [(n+1)x4] containing the scene descriptor
	  where n is the number of detected objects
	  [n,          0,      0,      0
	   obj1_label, obj1_X, obj1_Y, obj1_angle
	   obj2_label, obj2_X, obj2_Y, obj2_angle
	   ...
  	   objn_label, objn_X, objn_Y, objn_angle]

	   Example with 5 objects (categories: I, L, Q, S, T) in sample image "im01.png"

	   	obj_descriptor = {5,0,0,0; 'I',-20,-10,0; 'L',-10,10,0; 'Q',-5,-10,0; 'S',10,10,0; 'T',10,-10,0};

		Output "im01.dat" file content
		5,0,0,0
		I,-20,-10,0
		L,-10,10,0
		Q,-5,-10,0
		S,10,10,0
		T,10,-10,0

Optional (not needed for grading):
    - 2nd output "dbg": struct with every intermediate result (masks,
      markers, homography, axes, per-part fits) used by the helper scripts
      in ../scripts to draw the figures of the report.
    - 3rd input: a struct overriding any field of default_params() below.
      Pass descriptorFilename = '' to skip writing the .dat file.

Pipeline overview (each step is a local function further down this file):
    1. preprocess         RGB -> double + HSV planes
    2. detect_markers     4 bright round corner markers (scale reference)
    3. fit_homography     image pixels -> metric plane in cm (normalised DLT)
    4. detect_axes        white X / Y stripes (angle/offset voting + total
                          least squares) -> origin and X-axis direction
       parallax_fix       first-order correction of the part height
    5. segment_parts      chroma hysteresis + hue -> red / green / yellow
                          masks, closing + hole filling -> one blob per part
       split_by_cells     same-coloured parts in contact are separated by
                          partitioning their hollow cells into tetrominoes
    6. edge_orientation   grid direction (mod 90 deg) from image gradients
       fit_part           1.5 cm cell-grid template matching (shape + colour)
                          -> label, origin (X, Y) and orientation
    7. build_descriptor   alphabetical sort -> cell array -> .dat file
%}


% *** BEGINNING OF YOUR BLACK BOX SOLUTION ***

P = default_params();
if nargin >= 3 && isstruct(varargin{1})
    P = merge_params(P, varargin{1});
end

% ---- 1. Pre-processing ---------------------------------------------------
[rgb, hsv] = preprocess(image);
[imgH, imgW, ~] = size(rgb);

% ---- 2. Scale markers (four bright discs near the image corners) ---------
[markersPx, markerMask] = detect_markers(hsv, P);

% ---- 3. Homography: image pixel -> metric plane (cm, Y pointing up) ------
Hw = fit_homography(markersPx, P.markerWorld);
pxPerCm = mean([norm(markersPx(2,:)-markersPx(1,:)), ...
                norm(markersPx(3,:)-markersPx(4,:))]) / P.markerDX;

% ---- 4. Reference frame from the white X / Y stripes ---------------------
[axesInfo, whiteMask] = detect_axes(hsv, markerMask, Hw, P);
toFrame = @(px) world_to_frame(apply_homography(Hw, px), axesInfo);

% Parallax of the part height: parts are ~1 cm tall, so their top faces are
% magnified about the principal point (assumed = image centre) and their
% centre-facing side walls are visible. The silhouette is the union of the
% footprint scaled by 1..(1+alpha); shrinking it by (1+alpha/2) about the
% principal point recentres it on the footprint (first-order correction).
alpha = P.parallaxGain * pxPerCm;               % alpha ~ height / camera height
ppFrame = toFrame([imgW imgH] / 2 + 0.5);

% ---- 5. Part segmentation by colour --------------------------------------
[blobs, colourMasks] = segment_parts(hsv, markerMask, pxPerCm, P);

% ---- 6. Classification and pose estimation for every blob ----------------
parts = struct('label', {}, 'X', {}, 'Y', {}, 'angle', {}, 'colour', {}, ...
               'cost', {}, 'theta', {}, 'center', {}, 'polyFrame', {}, ...
               'cellsFrame', {}, 'ext', {}, 'dimsLocal', {}, ...
               'pixelIdx', {}, 'area', {});
toPartFrame = @(idx) parallax_fix(toFrame(idx_to_xy(idx, imgH)), ppFrame, alpha);
for b = 1:numel(blobs)
    area = numel(blobs(b).pixelIdx) / pxPerCm^2;  % approx. area in cm^2
    if area < P.minAreaFrac * P.partArea
        continue;                                 % noise / fragment
    end
    thetaEdge = edge_orientation(hsv(:,:,2), blobs(b).pixelIdx, toFrame, P);
    pieces = {blobs(b).pixelIdx};
    if area > P.maxAreaFrac * P.partArea
        % several same-coloured parts in contact -> split on the cell lattice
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
        parts(end+1) = p; %#ok<AGROW>
    end
end

% ---- 7. Build the scene descriptor ----------------------------------------
obj_descriptor = build_descriptor(parts, P);

if nargout > 1
    dbg = struct('params', P, 'markersPx', markersPx, 'H', Hw, ...
        'pxPerCm', pxPerCm, 'axes', axesInfo, 'markerMask', markerMask, ...
        'whiteMask', whiteMask, 'colourMasks', colourMasks, ...
        'blobs', blobs, 'parts', parts);
end

if isempty(descriptorFilename)
    return;   % debug / batch mode: caller does not want a file
end

% *** END OF YOUR BLACK BOX SOLUTION ***


% Export obj_descriptor to ".dat" text descriptor file (make sure to set current path on Matlab where file will be saved).
writecell(obj_descriptor,descriptorFilename); % Write the object descriptor into output filename (e.g., 'im01.dat')
end


%% =========================================================================
%  PARAMETERS
%  =========================================================================
function P = default_params()
% Physical layout of the scene (from the challenge statement)
P.markerDX    = 100;                 % cm between markers along X
P.markerDY    = 50;                  % cm between markers along Y
% marker world positions: TL, TR, BR, BL  (X right, Y up, cm)
P.markerWorld = [-50 25; 50 25; 50 -25; -50 -25];
P.cell        = 1.5;                 % cm, side of one square unit of a part
P.partArea    = 4 * P.cell^2;        % cm^2, every part = 4 units

% Marker detection
P.markerV        = 0.80;   % brightness threshold (HSV value)
P.markerMinArea  = 5e-5;   % fraction of image area
P.markerMaxArea  = 4e-3;
P.markerMinCirc  = 0.65;   % area / (pi * rmax^2), 1 = perfect disc

% White stripes (reference axes)
P.whiteV       = 0.78;     % min brightness
P.whiteS       = 0.30;     % max saturation
P.axisMaxTilt  = 20;       % deg, search range around nominal direction
P.axisAngStep  = 0.25;     % deg
P.axisBin      = 0.25;     % cm, accumulator bin size
P.axisInlier   = 1.0;      % cm, inlier band for the final line fit
P.stripeWidth  = 1.0;      % cm, physical width of the white stripes
P.axisMinInliers = 300;    % fewer stripe pixels -> use the marker frame

% Colour segmentation (hue in [0,1))
% chroma C = max(R,G,B) - min(R,G,B) = S*V: grey background and shadows
% stay below ~0.06, part surfaces (even washed-out top faces) exceed ~0.2
P.minChromaWeak   = 0.12;      % hysteresis: weak pixels are kept only if
P.minChromaStrong = 0.25;      % 8-connected to strong (clearly coloured) ones
P.hueRed      = [0.92 0.05];   % wraps around 0
P.hueYellow   = [0.05 0.21];
P.hueGreen    = [0.24 0.52];
P.closeCm     = 0.20;          % closing radius (cm) before hole filling
P.openCm      = 0.10;          % opening radius (cm) to remove speckles
P.minAreaFrac = 0.45;          % blobs smaller than this * partArea are noise
P.maxAreaFrac = 2.00;          % larger blobs are treated as touching parts
P.minHoleCm2  = 0.25;          % smallest hole accepted as a part cell
P.borderMargin = 2;            % px, blobs touching the border are dropped

% Classification / pose
P.colourPenalty = 1.5;         % cost added when shape and colour disagree
P.dimWeight     = 1.0;         % cost per cm of bounding box size mismatch
P.edgeBlurCm    = 0.2;         % silhouettes are ~0.2 cm larger than nominal
% alpha = parallaxGain * pxPerCm; 0.027 at 16.8 px/cm was measured on the
% sample images (silhouette growth vs distance to the image centre)
P.parallaxGain  = 0.027 / 16.8;
P.edgeMinCoherence = 0.2;      % below: fall back to min-area rectangle
P.angleCoarse   = 1.0;         % deg, min-area rectangle coarse step
P.angleFine     = 0.05;        % deg, refinement step
P.posDecimals   = 1;           % rounding of X / Y in the output (cm)
P.angDecimals   = 1;           % rounding of the angle in the output (deg)

% Templates in "cell" units. Row 1 = bottom row, column 1 = left column,
% origin = bottom-left corner of the bounding box, orientation = +X.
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


%% =========================================================================
%  1. PRE-PROCESSING
%  =========================================================================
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


%% =========================================================================
%  2. SCALE MARKERS
%  =========================================================================
function [markersPx, markerMask] = detect_markers(hsv, P)
% Bright, compact, disc-shaped blobs; keep the one closest to each corner.
[imgH, imgW, ~] = size(hsv);
nPix = imgH * imgW;
V = hsv(:, :, 3);
% progressively relax brightness / roundness until 4 candidates are found
for relax = 0:3
    thrV = P.markerV - 0.08 * relax;
    minCirc = P.markerMinCirc - 0.05 * relax;
    bright = imfill(V > thrV, 'holes');
    [L, n] = bwlabel(bright, 8);
    stats = regionprops(L, 'Area', 'PixelIdxList');
    cand = zeros(0, 3);     % [x y area]
    for i = 1:n
        a = stats(i).Area;
        if a < P.markerMinArea*nPix || a > P.markerMaxArea*nPix, continue; end
        [r, c] = ind2sub([imgH imgW], stats(i).PixelIdxList);
        ctr = [mean(c) mean(r)];
        rmax = max(hypot(c - ctr(1), r - ctr(2))) + 0.5;
        if a / (pi * rmax^2) < minCirc, continue; end
        cand(end+1, :) = [ctr a]; %#ok<AGROW>
    end
    if size(cand, 1) >= 4, break; end
end
if size(cand, 1) < 4
    error('obj_inspect:markers', ...
          'Only %d scale marker candidates found (4 needed).', size(cand,1));
end

corners = [1 1; imgW 1; imgW imgH; 1 imgH];          % TL TR BR BL
markersPx = zeros(4, 2);
used = false(size(cand, 1), 1);
for k = 1:4
    d = hypot(cand(:,1) - corners(k,1), cand(:,2) - corners(k,2));
    d(used) = inf;
    [~, j] = min(d);
    used(j) = true;
    markersPx(k, :) = cand(j, 1:2);
end

% mask of the chosen markers (slightly dilated) so that later steps ignore
% them: the yellow markers would otherwise look like yellow parts and the
% white one like a piece of stripe
markerMask = false(imgH, imgW);
for k = 1:4
    d = hypot(cand(:,1) - markersPx(k,1), cand(:,2) - markersPx(k,2));
    [~, j] = min(d);
    rad = sqrt(cand(j,3) / pi) * 1.8 + 3;
    [xx, yy] = meshgrid(1:imgW, 1:imgH);
    markerMask = markerMask | hypot(xx - markersPx(k,1), yy - markersPx(k,2)) <= rad;
end
end


%% =========================================================================
%  3. HOMOGRAPHY  (normalised DLT, 4+ point correspondences)
%  =========================================================================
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


%% =========================================================================
%  4. REFERENCE AXES  (white stripes)
%  =========================================================================
function [ax, whiteMask] = detect_axes(hsv, markerMask, H, P)
% White pixels are mapped to the metric plane, where a small custom Hough
% search (angle x offset) finds the two stripes; each is then refined with
% an orthogonal (total least squares) line fit on its inliers.
S = hsv(:, :, 2); V = hsv(:, :, 3);
whiteMask = V > P.whiteV & S < P.whiteS & ~markerMask;
whiteMask = bwareaopen(whiteMask, 200);

[r, c] = find(whiteMask);
step = max(1, floor(numel(r) / 60000));         % subsample for speed
r = r(1:step:end); c = c(1:step:end);
pw = apply_homography(H, [c r]);

ax.xLine = find_stripe(pw, 0,  P);              % ~horizontal stripe
ax.yLine = find_stripe(pw, 90, P);              % ~vertical stripe
ax.fallback = false;
if min(ax.xLine.nInliers, ax.yLine.nInliers) < P.axisMinInliers
    % stripes not found: fall back on the marker rectangle (its centre and
    % its X direction), which is the nominal position of the axes
    ax.xLine = struct('pt', [0 0], 'dir', [1 0], 'nInliers', 0);
    ax.yLine = struct('pt', [0 0], 'dir', [0 1], 'nInliers', 0);
    ax.fallback = true;
end

% Orient direction vectors: X axis towards +X, Y axis towards +Y
dx = ax.xLine.dir; if dx(1) < 0, dx = -dx; end
dy = ax.yLine.dir; if dy(2) < 0, dy = -dy; end
ax.xLine.dir = dx; ax.yLine.dir = dy;

% Origin = intersection of the two centre lines
A = [dx(:) -dy(:)];
t = A \ (ax.yLine.pt(:) - ax.xLine.pt(:));
ax.origin = ax.xLine.pt + t(1) * dx;

% Frame: u along the visible X axis (0 deg), v = u rotated by +90 deg
ax.u = dx;
ax.v = [-dx(2) dx(1)];
ax.xAngleDeg   = atan2d(dx(2), dx(1));          % tilt of X axis (metric plane)
ax.skewDeg     = acosd(abs(dx * dy')) - 90;     % deviation from 90 deg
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
% iterative TLS refinement on inliers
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
% linear pixel index -> [x y] = [column row]
xy = [floor((idx(:) - 1) / imgH) + 1, mod(idx(:) - 1, imgH) + 1];
end

function f = parallax_fix(f, pp, alpha)
f = pp + (f - pp) / (1 + alpha / 2);
end


%% =========================================================================
%  5. PART SEGMENTATION
%  =========================================================================
function [blobs, masks] = segment_parts(hsv, markerMask, pxPerCm, P)
[imgH, imgW, ~] = size(hsv);
Hh = hsv(:, :, 1); S = hsv(:, :, 2); V = hsv(:, :, 3);
C = S .* V;                                   % chroma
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
    % hysteresis: weak pixels survive only when 8-connected to strong ones
    % (the washed-out top faces of the thin walls are only weakly saturated)
    m = imreconstruct(strong & w, w, 8);
    masks.(names{k}) = m;
    closed = imclose(m, strel('disk', rClose, 0)); % bridge thin frame walls
    m = imfill(closed, 'holes');                    % hollow cells -> solid
    m = imopen(m, strel('disk', rOpen, 0));         % remove speckles / spurs
    m = bwareaopen(m, minPix);
    % cell interiors = inside the part but not clearly coloured (the
    % weak mask also covers the shaded inner walls, so use the strong one)
    holes = imopen(m & ~(strong & hueIn.(names{k})), strel('disk', 2, 0));
    masks.([names{k} 'Filled']) = m;
    [L, n] = bwlabel(m, 8);
    st = regionprops(L, 'PixelIdxList', 'BoundingBox');
    for i = 1:n
        bb = st(i).BoundingBox;  % [x y w h], x/y = upper-left corner - 0.5
        if bb(1) < P.borderMargin || bb(2) < P.borderMargin || ...
           bb(1) + bb(3) > imgW - P.borderMargin || ...
           bb(2) + bb(4) > imgH - P.borderMargin
            continue;   % part not fully visible -> ignored by specification
        end
        idx = st(i).PixelIdxList;
        blobs(end+1) = struct('pixelIdx', idx, 'holeIdx', idx(holes(idx)), ...
                              'colour', names{k}); %#ok<AGROW>
    end
end
end

function pieces = split_by_cells(blob, theta, toPartFrame, imgH, P)
% Split a blob made of several same-coloured parts in contact.
% Every part is hollow, so each 1.5 cm cell shows up as a hole. The blob's
% holes are partitioned (exhaustive search, the blobs are small) into
% groups of 4 whose centres sit on a 1.5 cm grid aligned with the grid
% direction theta AND form a tetromino allowed for the blob colour. When
% several partitions are valid, the one whose cut runs through the
% thickest walls (two outer walls side by side) wins. Finally every blob
% pixel goes to the part owning the nearest hole.
pieces = {blob.pixelIdx};
if isnan(theta) || isempty(blob.holeIdx), return; end
R = [cosd(theta) -sind(theta); sind(theta) cosd(theta)];

% --- holes -> centres / extents in local grid coordinates (cm)
hm = false(imgH, ceil(max(blob.pixelIdx) / imgH));
hm(blob.holeIdx) = true;
[Lh, nh] = bwlabel(hm, 4);
H = zeros(0, 7);                         % [cx cy lox loy hix hiy area]
for i = 1:nh
    q = toPartFrame(find(Lh == i)) * R;
    if size(q, 1) < 5, continue; end
    k = convhull(q(:, 1), q(:, 2));
    ar = polyarea(q(k, 1), q(k, 2));
    if ar < P.minHoleCm2 || ar > P.cell^2, continue; end
    H(end+1, :) = [mean(q, 1) min(q, [], 1) max(q, [], 1) ar]; %#ok<AGROW>
end
nPart = round(size(H, 1) / 4);
if nPart < 2, return; end
[~, order] = sort(H(:, 7), 'descend');   % drop the least convincing holes
H = H(order(1:min(end, 4 * nPart)), :);
if size(H, 1) ~= 4 * nPart, return; end

% --- exhaustive partition into allowed tetrominoes
allowed = find(strcmp(P.colours, blob.colour));
sols = enumerate_partitions(H(:, 1:2), 1:size(H, 1), allowed, P);
if isempty(sols), return; end
best = 1; bestScore = -inf;
for k = 1:numel(sols)
    sc = cut_wall_score(H, sols{k}, P);
    if sc > bestScore, bestScore = sc; best = k; end
end
owner = sols{best};

% --- pixels -> nearest hole centre -> part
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
% mean wall thickness between neighbouring holes that belong to different
% parts (two walls -> thicker); larger is a more plausible cut
sc = 0; n = 0;
for a = 1:size(H, 1)
    for b = 1:size(H, 1)
        if owner(a) == owner(b), continue; end
        d = H(b, 1:2) - H(a, 1:2);
        for ax = 1:2
            o = 3 - ax;
            if d(ax) > 0.6 * P.cell && d(ax) < 1.6 * P.cell && abs(d(o)) < 0.6 * P.cell
                sc = sc + H(b, 2 + ax) - H(a, 4 + ax);   % lo(b) - hi(a)
                n = n + 1;
            end
        end
    end
end
if n > 0, sc = sc / n; end
end

function out = enumerate_partitions(ctr, remaining, allowed, P)
% all ways to cover the holes "remaining" with tetrominoes from "allowed";
% each result is an owner vector over all holes (values 1..nParts)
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
        out{end+1} = o; %#ok<AGROW>
        if numel(out) > 200, return; end
    end
end
end

function ok = is_allowed_tetromino(ctr, allowed, P)
% 4 hole centres -> integer cells (relative to the first one); they must
% lie on the 1.5 cm grid and match one of the allowed templates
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


%% =========================================================================
%  6. CLASSIFICATION + POSE OF ONE PART
%  =========================================================================
function p = fit_part(pts, colour, P, thetaEdge)
% pts: N x 2 blob pixel positions in the reference frame (cm).
% (a) grid orientation theta in [0,90): edge-based estimate when available,
%     minimum-area rectangle otherwise
if nargin >= 4 && ~isnan(thetaEdge)
    theta = thetaEdge;
else
    theta = min_area_rect_angle(pts, P);
end
R = [cosd(theta) -sind(theta); sind(theta) cosd(theta)];
loc = pts * R;                               % rotate by -theta
lo = min(loc, [], 1); hi = max(loc, [], 1);
ctrLoc = (lo + hi) / 2;
ext = hi - lo;

% (b) match every template (all 4 rotations) on an occupancy grid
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
        cands(end+1, :) = [c k cost]; %#ok<AGROW>
    end
end
[~, i] = min(cands(:, 3));
cls = cands(i, 1);
% (c) among equivalent rotations (shape symmetry) keep the smallest |angle|
same = cands(cands(:,1) == cls & abs(cands(:,3) - cands(i,3)) < 1e-6, 2);
angs = wrap180(theta + 90 * same);
[~, j] = min(abs(angs) + 1e-9 * (angs < 0));  % tie +/-90 -> prefer +90
ang = angs(j);

% (d) origin = bounding-box centre + rotated offset of the template corner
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
    'polyFrame',  poly, ...                           % bounding box outline
    'cellsFrame', cell_outline(T0, Ra, origin, P.cell), ...
    'ext',        ext, ...                            % measured size (cm)
    'dimsLocal',  [size(Tk, 2) size(Tk, 1)] * P.cell, ... % nominal size
    'pixelIdx',   [], ...
    'area',       0);
end

function theta = edge_orientation(S, pixelIdx, toFrame, P)
% Dominant grid direction (mod 90 deg) from the image gradients inside and
% around the part. All edges of a polyomino (outer outline AND the walls
% between the hollow cells) are parallel to its two grid axes, so the
% angles phi of the edge tangents, once mapped to the reference frame,
% cluster at theta and theta+90. The 4-fold circular mean
% arg(sum w*exp(4i*phi))/4 averages them robustly (Bigun-style estimator).
[imgH, imgW] = size(S);
[r, c] = ind2sub([imgH imgW], pixelIdx);
pad = 4;
r0 = max(1, min(r) - pad); r1 = min(imgH, max(r) + pad);
c0 = max(1, min(c) - pad); c1 = min(imgW, max(c) + pad);
crop = S(r0:r1, c0:c1);
mask = false(size(crop));
mask(sub2ind(size(crop), r - r0 + 1, c - c0 + 1)) = true;
mask = imdilate(mask, strel('disk', pad, 0));
% Sobel gradients of a lightly smoothed saturation image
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
% local Jacobian of pixel -> frame mapping at the blob centre
ctr = [mean(c) mean(r)];
f0 = toFrame(ctr);
J = [toFrame(ctr + [1 0]) - f0; toFrame(ctr + [0 1]) - f0]';  % columns
% edge tangent in pixels = gradient rotated by 90 deg; map to the frame
t = J * [-gy'; gx'];
phi = atan2(t(2,:), t(1,:));
z = sum(w' .* exp(4i * phi));
if abs(z) / sum(w) < P.edgeMinCoherence
    theta = NaN;        % no clear grid direction -> caller falls back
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
% fraction of each grid cell covered by the blob (1 = full)
ix = min(nx, max(1, floor((loc(:,1) - lo(1)) / max(ext(1), eps) * nx) + 1));
iy = min(ny, max(1, floor((loc(:,2) - lo(2)) / max(ext(2), eps) * ny) + 1));
cnt = accumarray([iy ix], 1, [ny nx]);
full = numel(ix) / max(1, nnz(cnt > 0.5 * max(cnt(:))));
occ = min(1, cnt / max(full, 1));
end

function T = rot_template(T, k)
% rotate a "row 1 = bottom" template by k*90 deg counter-clockwise
T = flipud(rot90(flipud(T), k));
end

function a = wrap180(a)
a = mod(a + 180, 360) - 180;
a(a == -180) = 180;
end

function poly = cell_outline(T, Ra, origin, cellSz)
% squares of the occupied template cells, NaN-separated (display only)
[iy, ix] = find(T);
sq = [0 1 1 0 0; 0 0 1 1 0];
poly = zeros(0, 2);
for k = 1:numel(ix)
    xy = [(ix(k) - 1 + sq(1,:)); (iy(k) - 1 + sq(2,:))] * cellSz;
    poly = [poly; (Ra * xy)' + origin; NaN NaN]; %#ok<AGROW>
end
end


%% =========================================================================
%  7. OUTPUT DESCRIPTOR
%  =========================================================================
function D = build_descriptor(parts, P)
n = numel(parts);
D = cell(n + 1, 4);
D(1, :) = {n, 0, 0, 0};
if n == 0, return; end
labels = {parts.label};
X = [parts.X]; Y = [parts.Y];
% alphabetical by label, then left-to-right, then bottom-to-top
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
if y == 0, y = 0; end       % avoid "-0" in the text file
end
