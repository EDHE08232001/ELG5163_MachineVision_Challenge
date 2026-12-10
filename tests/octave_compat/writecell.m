function writecell(C, filename)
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
