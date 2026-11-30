function imageDir = get_image_dir()
%GET_IMAGE_DIR Folder holding the 12 sample images (data/images).
root = fileparts(fileparts(mfilename('fullpath')));
imageDir = fullfile(root, 'data', 'images');
if isempty(dir(fullfile(imageDir, '*.png')))
    error('get_image_dir:missing', 'No .png images found in %s', imageDir);
end
end
