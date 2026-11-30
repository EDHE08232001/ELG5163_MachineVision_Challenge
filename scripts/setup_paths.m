function root = setup_paths()
%SETUP_PATHS Add the project folders to the path (MATLAB or GNU Octave).
%   root = setup_paths() returns the repository root folder.
%   Under Octave it also loads the image package and adds a small
%   writecell() replacement (Octave has no built-in writecell).

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'src'));
addpath(here);

if exist('OCTAVE_VERSION', 'builtin') ~= 0
    pkg load image;
    addpath(fullfile(root, 'tests', 'octave_compat'));
end
end
