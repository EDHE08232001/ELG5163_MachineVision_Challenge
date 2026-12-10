function imageDir = get_image_dir()
root = fileparts(fileparts(mfilename('fullpath')));
imageDir = fullfile(root, 'data', 'images');
if isempty(dir(fullfile(imageDir, '*.png')))
    error('get_image_dir:missing', 'No .png images found in %s', imageDir);
end
end
