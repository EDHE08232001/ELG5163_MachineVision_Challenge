function results = run_all(imageDir, outDir)
%RUN_ALL Run obj_inspect on every .png image of a folder.
%   run_all()                       uses data/images -> outputs/dat
%   run_all(imageDir, outDir)       custom folders
%   results = run_all(...)          struct array {name, descriptor, time}
%
%   Exactly mimics the grading call for every image:
%       image = imread('imXX.png');
%       obj_descriptor = obj_inspect(image, 'imXX.dat');

root = setup_paths();
if nargin < 1 || isempty(imageDir), imageDir = get_image_dir(); end
if nargin < 2 || isempty(outDir),   outDir   = fullfile(root, 'outputs', 'dat'); end
if ~exist(outDir, 'dir'), mkdir(outDir); end

files = dir(fullfile(imageDir, '*.png'));
results = struct('name', {}, 'descriptor', {}, 'time', {});
for k = 1:numel(files)
    [~, name] = fileparts(files(k).name);
    image = imread(fullfile(imageDir, files(k).name));
    t0 = tic;
    obj_descriptor = obj_inspect(image, fullfile(outDir, [name '.dat']));
    dt = toc(t0);
    results(end+1) = struct('name', name, 'descriptor', {obj_descriptor}, ...
                            'time', dt); %#ok<AGROW>
    fprintf('%s: %d part(s) in %.2f s\n', name, obj_descriptor{1,1}, dt);
    for r = 2:size(obj_descriptor, 1)
        fprintf('    %s  X=%7.1f  Y=%7.1f  angle=%7.1f\n', obj_descriptor{r,:});
    end
end
% one combined file with every descriptor (handy for the report appendix)
fid = fopen(fullfile(fileparts(outDir), 'all_descriptors.txt'), 'w');
for k = 1:numel(results)
    fprintf(fid, '=== %s.dat ===\n', results(k).name);
    fprintf(fid, '%s\n', strtrim(fileread(fullfile(outDir, [results(k).name '.dat']))));
    fprintf(fid, '\n');
end
fclose(fid);
fprintf('Descriptors written to %s\n', outDir);
end
