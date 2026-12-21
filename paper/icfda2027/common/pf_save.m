function pf_save(f, outdir, name)
%PF_SAVE  Writes the figure as PDF and PNG into outdir and closes it.
if ~exist(outdir, 'dir'), mkdir(outdir); end
print(f, fullfile(outdir, [name '.pdf']), '-dpdf'); print(f, fullfile(outdir, [name '.png']), '-dpng', '-r200'); close(f);
end
