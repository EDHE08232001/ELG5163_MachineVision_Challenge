function root = setup_paths()

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'src'));
addpath(here);

if exist('OCTAVE_VERSION', 'builtin') ~= 0
    pkg load image;
    addpath(fullfile(root, 'tests', 'octave_compat'));
end
end
