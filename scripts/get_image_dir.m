function imageDir = get_image_dir()
%GET_IMAGE_DIR Folder holding the sample images (data/images).
%   On first use the images are extracted from
%   challenge_instructions/images.zip, so the repository does not need to
%   store a second copy of them.

root = fileparts(fileparts(mfilename('fullpath')));
imageDir = fullfile(root, 'data', 'images');
if isempty(dir(fullfile(imageDir, '*.png')))
    zipFile = fullfile(root, 'challenge_instructions', 'images.zip');
    fprintf('Extracting %s -> %s\n', zipFile, imageDir);
    if ~exist(imageDir, 'dir'), mkdir(imageDir); end
    unzip(zipFile, imageDir);
end
end
