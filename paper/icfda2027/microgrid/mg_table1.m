function mg_table1(D)
%MG_TABLE1  Prints Table 1 of the paper (window IAE of the frequency deviation, whole-run IAE in
%   brackets) from data/table1_result.csv, and the change of the tuned VFOPID against the others.
%   MG_TABLE1(D) reads table1_result.csv from folder D instead (e.g. ../simulink/data).
here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(D), D = fullfile(here, 'data'); end
fn = fullfile(D, 'table1_result.csv'); fprintf('\nTable 1 from %s\n', fn);
fid = fopen(fn, 'r'); L = {}; s = fgetl(fid);
while ischar(s), L{end + 1} = s; s = fgetl(fid); end %#ok<AGROW>
fclose(fid);
W = zeros(4, 11); A = zeros(4, 11); names = cell(4, 1);
for c = 1:4
    p = strsplit(L{2 * c}, ','); q = strsplit(L{2 * c + 1}, ',');          % "PID, fixed" holds one comma
    names{c} = [p{1} ',' p{2}]; W(c, :) = str2double(p(4:14)); A(c, :) = str2double(q(4:14));
end
sc = {'Base', 'Prof. A', 'Prof. B', 'Low H', 'Load step', 'Volatile', 'Small ESS'};
fprintf('\nTable 1: window IAE (whole-run IAE)\n%-15s', ''); fprintf('%-14s', sc{:}); fprintf('\n');
for c = 1:4
    fprintf('%-15s', names{c}); for s = 1:7, fprintf('%-14s', sprintf('%.2f (%.1f)', W(c, s), A(c, s))); end; fprintf('\n');
end
fprintf('\nRenewable outage, window IAE at 200/100/50/25 %% inertia\n');
for c = 1:4, fprintf('%-15s%s\n', names{c}, sprintf('%-8.2f', W(c, 8:11))); end
fprintf('\nTuned VFOPID against fixed FOPID [%%]: %s\n', mat2str(round(100 * (W(4, :) ./ W(2, :) - 1))));
fprintf('Tuned VFOPID against tuned PID   [%%]: %s\n\n', mat2str(round(100 * (W(4, :) ./ W(3, :) - 1))));
end
