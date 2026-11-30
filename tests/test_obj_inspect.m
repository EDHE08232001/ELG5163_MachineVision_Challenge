function ok = test_obj_inspect()
%TEST_OBJ_INSPECT Regression checks of obj_inspect on the sample images.
%   Runs in MATLAB and GNU Octave:   >> addpath tests; test_obj_inspect
%
%   1. im01 against the reference descriptor given in the template
%   2. part count and labels of every sample image (manually verified)
%   3. im07 against its evidently designed layout (parts on the axes)
%   4. im09 / im10 / im11 (same parts, camera moved) give the same poses
%   5. the .dat file follows the required format

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'scripts'));
setup_paths();
imgDir = get_image_dir();
tmpDir = tempname; mkdir(tmpDir);

TOL_POS = 1.0;      % cm
TOL_ANG = 2.5;      % deg
nFail = 0;

% ---------------------------------------------------------------- 1 ----
ref = {5,0,0,0; 'I',-20,-10,0; 'L',-10,10,0; 'Q',-5,-10,0; 'S',10,10,0; 'T',10,-10,0};
D = run_one(imgDir, 'im01', '');
nFail = nFail + check(isequal(D(:,1), ref(:,1)), 'im01: count and labels match the reference');
nFail = nFail + check(max_pose_error(D, ref) <= TOL_POS, ...
    sprintf('im01: poses within %.1f cm / %.1f deg of the reference', TOL_POS, TOL_ANG), ...
    max_pose_error(D, ref), max_ang_error(D, ref) <= TOL_ANG);

% ---------------------------------------------------------------- 2 ----
expected = struct( ...
    'im00', '',            'im01', 'ILQST',  'im02', 'ILQST', ...
    'im03', 'ILQST',       'im04', 'ILQST',  'im05', 'IILLQQSSTT', ...
    'im06', 'LLLLQQQQ',    'im07', 'ILQTT',  'im08', 'ILLQST', ...
    'im09', 'ILQST',       'im10', 'ILQST',  'im11', 'ILQST');
names = fieldnames(expected);
res = struct();
for k = 1:numel(names)
    D = run_one(imgDir, names{k}, '');
    res.(names{k}) = D;
    got = [D{2:end, 1}];
    if isempty(got), got = ''; end
    nFail = nFail + check(D{1,1} == numel(expected.(names{k})) && ...
        strcmp(got, expected.(names{k})), ...
        sprintf('%s: %d part(s) "%s"', names{k}, D{1,1}, got));
end

% ---------------------------------------------------------------- 3 ----
ref07 = {5,0,0,0; 'I',0,-20,0; 'L',0,20,180; 'Q',0,-1.5*sqrt(2),45; ...
         'T',-20,0,-90; 'T',20,0,90};
D = res.im07;
nFail = nFail + check(max_pose_error(D, ref07) <= TOL_POS && ...
    max_ang_error(D, ref07) <= TOL_ANG, 'im07: matches the designed layout', ...
    max_pose_error(D, ref07));

% ---------------------------------------------------------------- 4 ----
for other = {'im10', 'im11'}
    D = res.(other{1});
    nFail = nFail + check(max_pose_error(D, res.im09) <= 0.5 && ...
        max_ang_error(D, res.im09) <= TOL_ANG, ...
        sprintf('%s: same poses as im09 (camera moved, scene unchanged)', other{1}), ...
        max_pose_error(D, res.im09));
end

% ---------------------------------------------------------------- 5 ----
f = fullfile(tmpDir, 'im05.dat');
D = run_one(imgDir, 'im05', f);
txt = strtrim(fileread(f));
lines = regexp(txt, '\r?\n', 'split');
first = strsplit(lines{1}, ',');
labels = cellfun(@(s) s(1), lines(2:end));
nFail = nFail + check(numel(lines) == D{1,1} + 1 && str2double(first{1}) == D{1,1} ...
    && all(str2double(first(2:4)) == 0) && issorted(double(labels)) ...
    && all(cellfun(@(s) numel(strsplit(s, ',')), lines) == 4), ...
    'im05.dat: n+1 rows x 4 columns, header "n,0,0,0", labels sorted');

rmdir(tmpDir, 's');
ok = nFail == 0;
if ok
    fprintf('\nAll tests passed.\n');
else
    error('test_obj_inspect:failed', '%d test(s) failed.', nFail);
end
end


function D = run_one(imgDir, name, outFile)
image = imread(fullfile(imgDir, [name '.png']));
D = obj_inspect(image, outFile);
end

function n = check(cond, msg, value, extra)
if nargin >= 4, cond = cond && extra; end
if nargin >= 3
    msg = sprintf('%s  [max pos err %.2f cm]', msg, value);
end
if cond
    fprintf('PASS  %s\n', msg); n = 0;
else
    fprintf('FAIL  %s\n', msg); n = 1;
end
end

function e = max_pose_error(D, R)
% greedy matching of rows with the same label, max position error
e = 0;
[pairs, ok] = match_rows(D, R);
if ~ok, e = inf; return; end
for k = 1:size(pairs, 1)
    a = D(pairs(k,1), :); b = R(pairs(k,2), :);
    e = max(e, hypot(a{2} - b{2}, a{3} - b{3}));
end
end

function e = max_ang_error(D, R)
e = 0;
[pairs, ok] = match_rows(D, R);
if ~ok, e = inf; return; end
for k = 1:size(pairs, 1)
    a = D(pairs(k,1), :); b = R(pairs(k,2), :);
    period = 360;
    if a{1} == 'Q', period = 90; elseif any(a{1} == 'IS'), period = 180; end
    d = mod(a{4} - b{4} + period/2, period) - period/2;
    e = max(e, abs(d));
end
end

function [pairs, ok] = match_rows(D, R)
pairs = zeros(0, 2);
ok = size(D, 1) == size(R, 1);
if ~ok, return; end
used = false(size(R, 1), 1);
for i = 2:size(D, 1)
    best = 0; bd = inf;
    for j = 2:size(R, 1)
        if used(j) || ~strcmp(D{i,1}, R{j,1}), continue; end
        d = hypot(D{i,2} - R{j,2}, D{i,3} - R{j,3});
        if d < bd, bd = d; best = j; end
    end
    if best == 0, ok = false; return; end
    used(best) = true;
    pairs(end+1, :) = [i best]; %#ok<AGROW>
end
end
