function writecell(C, filename)
% Minimal stand-in for MATLAB's writecell (R2019a+) so that obj_inspect.m
% can be exercised under GNU Octave. Only added to the path by the helper
% scripts when running in Octave; MATLAB uses its built-in writecell.
fid = fopen(filename, 'w');
if fid < 0, error('writecell:open', 'Cannot open %s', filename); end
for r = 1:size(C, 1)
    for c = 1:size(C, 2)
        v = C{r, c};
        if ischar(v)
            fprintf(fid, '%s', v);
        else
            fprintf(fid, '%s', num2str(v, 15));
        end
        if c < size(C, 2), fprintf(fid, ','); end
    end
    fprintf(fid, '\n');
end
fclose(fid);
end
