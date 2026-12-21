function ok = setup_toolbox()
%SETUP_TOOLBOX  Puts the VFOPID toolbox (FOMCON folder controllers/vfopid and its tests) on the path.
%   Looked for, in this order: already on the path; the environment variable VFOPID_TOOLBOX;
%   the VFOPID repository root when this package sits in its paper/icfda2027 folder;
%   a folder "vfopid" or a FOMCON copy (folder name containing "fomcon") next to this package
%   or up to three folders above it.
%   Returns false when it is not found. Figs. 2 and 3 are then drawn from the stored data.
ok = exist('vfracpid', 'file') == 2 && exist('vfopid_fopid_simple_plant', 'file') == 2;
if ok, return; end
here = fileparts(mfilename('fullpath')); cand = {getenv('VFOPID_TOOLBOX')}; up = here;
for lev = 1:3                                            % look next to this package and up to three folders above it
    up = fileparts(up); cand{end + 1} = up; cand{end + 1} = fullfile(up, 'vfopid'); d = dir(up); %#ok<AGROW>
    for i = 1:numel(d)
        if d(i).isdir && ~isempty(strfind(lower(d(i).name), 'fomcon')), cand{end + 1} = fullfile(up, d(i).name, 'controllers', 'vfopid'); end %#ok<AGROW>
    end
end
for i = 1:numel(cand)
    c = cand{i};
    if ~isempty(c) && exist(fullfile(c, 'tests'), 'dir')
        addpath(genpath(c)); ok = exist('vfracpid', 'file') == 2 && exist('vfopid_fopid_simple_plant', 'file') == 2;
        if ok, fprintf('VFOPID toolbox found in %s\n', c); return; end
    end
end
end
