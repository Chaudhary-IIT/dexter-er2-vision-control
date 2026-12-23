function er2_write_csv(fname, header, rows)
% Write a cell array of numbers and strings as CSV.
fid = fopen(fname, 'w');
if fid < 0, error('Cannot open %s for writing', fname); end
fprintf(fid, '%s\n', strjoin(header, ','));
for r = 1:size(rows, 1)
    parts = cell(1, size(rows, 2));
    for c = 1:size(rows, 2)
        v = rows{r, c};
        if ischar(v)
            parts{c} = v;
        elseif isempty(v)
            parts{c} = '';
        else
            parts{c} = sprintf('%.6g', v);
        end
    end
    fprintf(fid, '%s\n', strjoin(parts, ','));
end
fclose(fid);
end
