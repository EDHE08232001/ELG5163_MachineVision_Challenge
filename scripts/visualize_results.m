function visualize_results(names, outDir, showSteps)
%VISUALIZE_RESULTS Save annotated overlays of the obj_inspect results.
%   visualize_results()                     all images in data/images
%   visualize_results({'im01','im08'})      selected images
%   visualize_results(names, outDir)        custom output folder
%   visualize_results(names, outDir, true)  also save intermediate steps
%                                           (masks) for the report
%
%   Overlay legend:
%     cyan circles   detected scale markers
%     magenta lines  fitted X / Y stripe centre lines, white dot = origin
%     coloured cells fitted part templates, black dot = part origin,
%                    arrow = part orientation, text = label (X, Y, angle)

root = setup_paths();
imageDir = get_image_dir();
if nargin < 1 || isempty(names)
    f = dir(fullfile(imageDir, '*.png'));
    names = cellfun(@(s) s(1:end-4), {f.name}, 'UniformOutput', false);
elseif ischar(names)
    names = {names};
end
if nargin < 2 || isempty(outDir), outDir = fullfile(root, 'outputs', 'figures'); end
if nargin < 3, showSteps = false; end
if ~exist(outDir, 'dir'), mkdir(outDir); end

for k = 1:numel(names)
    image = imread(fullfile(imageDir, [names{k} '.png']));
    [D, dbg] = obj_inspect(image, '');
    save_overlay(image, D, dbg, fullfile(outDir, [names{k} '_overlay.png']));
    if showSteps
        save_steps(image, dbg, outDir, names{k});
    end
    fprintf('%s: figure(s) saved\n', names{k});
end
end


function save_overlay(image, D, dbg, file)
Hinv = inv(dbg.H);
toPx = @(f) frame_to_px(f, dbg.axes, Hinv);

[h, w, ~] = size(image);
fig = figure('Visible', 'off', 'Position', [0 0 w h] / 1.5, 'Color', 'k');
imshow(image); hold on;
% axes fill the whole figure so overlay pixels line up with image pixels
set(gca, 'Position', [0 0 1 1], 'XLim', [0.5 w + 0.5], 'YLim', [0.5 h + 0.5]);
axis off;

% markers
m = dbg.markersPx;
plot(m(:,1), m(:,2), 'co', 'MarkerSize', 18, 'LineWidth', 2);

% axes (drawn from -60..60 cm along X and -35..35 cm along Y)
ax = toPx([-60 0; 60 0]); ay = toPx([0 -35; 0 35]); o = toPx([0 0]);
plot(ax(:,1), ax(:,2), 'm-', 'LineWidth', 1.5);
plot(ay(:,1), ay(:,2), 'm-', 'LineWidth', 1.5);
plot(o(1), o(2), 'wo', 'MarkerFaceColor', 'w', 'MarkerSize', 6);

colours = struct('I', [0 .6 0], 'L', [0 .9 .4], 'Q', [.9 0 0], ...
                 'S', [1 .6 0], 'T', [.8 .8 0]);
for i = 1:numel(dbg.parts)
    p = dbg.parts(i);
    c = toPx(p.cellsFrame);
    plot(c(:,1), c(:,2), '-', 'Color', colours.(p.label), 'LineWidth', 1.5);
    org = toPx([p.X p.Y]);
    tip = toPx([p.X p.Y] + 4 * [cosd(p.angle) sind(p.angle)]);
    plot([org(1) tip(1)], [org(2) tip(2)], 'b-', 'LineWidth', 2);
    plot(org(1), org(2), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 5);
    ctr = toPx(p.center);
    text(ctr(1) + 30, ctr(2) - 30, sprintf('%s (%.1f, %.1f, %.1f%s)', ...
        p.label, p.X, p.Y, p.angle, ' deg'), 'Color', 'w', ...
        'FontSize', 9, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0]);
end
text(20, 30, sprintf('%d part(s) detected', D{1,1}), 'Color', 'w', ...
     'FontSize', 12, 'FontWeight', 'bold', 'BackgroundColor', [0 0 0]);
hold off;
print(fig, file, '-dpng', '-r96');
close(fig);
end


function save_steps(image, dbg, outDir, name)
cm = dbg.colourMasks;
steps = { 'b_markers_mask', dbg.markerMask; ...
          'c_white_mask',   dbg.whiteMask; ...
          'd_colour_raw',   cat(3, cm.red, cm.green, cm.yellow); ...
          'e_colour_filled',cat(3, cm.redFilled | cm.yellowFilled, ...
                                   cm.greenFilled | cm.yellowFilled, ...
                                   false(size(cm.red))) };
for s = 1:size(steps, 1)
    img = steps{s, 2};
    if islogical(img), img = uint8(img) * 255; end
    imwrite(img, fullfile(outDir, sprintf('%s_step_%s.png', name, steps{s,1})));
end
end


function px = frame_to_px(f, ax, Hinv)
w = ax.origin + f(:,1) * ax.u + f(:,2) * ax.v;
ph = Hinv * [w ones(size(w,1),1)]';
px = (ph(1:2,:) ./ ph([3 3],:))';
end
