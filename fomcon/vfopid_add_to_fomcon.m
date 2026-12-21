function vfopid_add_to_fomcon(action)
%VFOPID_ADD_TO_FOMCON Put the VFOPID blocks into FOMCON's own Simulink library.
%
%   Usage: VFOPID_ADD_TO_FOMCON             add (or replace) the block
%          VFOPID_ADD_TO_FOMCON('remove')   restore FOMCON's original library
%
%   Adds the VFOPID block to FOMCON's library fod.slx (models/fod.slx, shown in
%   the Library Browser as "FOMCON Toolbox"), below its fractional PID
%   blocks and drawn in the same style (masked subsystems with a TeX
%   symbol, like "Fractional PID controller"):
%     "Variable-order FOPID controller"  inputs e, Kp, Ki, Kd, lambda, mu
%                                        output u     (vfopid_sys_in)
%
%   FOMCON is found through the MATLAB path (which('fod')), so FOMCON and
%   this toolbox must both be on the path (run vfopid_install first).
%   Before the first change it saves a copy of the original library as
%   models/fod_original.slx; 'remove' copies it back. Running it again
%   replaces the block. Requires Simulink.
%
%   The block calls vfopid_sys_in by name, so the
%   VFOPID folders must stay on the MATLAB path wherever FOMCON is used.
%
%   See also: vfopid_install, vfracpid, vfopid_simulink_build

    if nargin < 1, action = 'add'; end
    libFile = which('fod');
    if isempty(libFile) || ~endsWith(lower(libFile), '.slx')
        error('VFOPID:FOMCON', ['FOMCON''s Simulink library fod.slx is not on the MATLAB ' ...
            'path. Install FOMCON first (https://github.com/AlekseiTepljakov/fomcon-matlab) and ' ...
            'run its installer or addpath(genpath(<fomcon folder>)).']);
    end
    fomconRoot = fileparts(fileparts(libFile));   % <fomcon>/models/fod.slx
    fprintf('FOMCON library: %s\n', libFile);

    if strcmpi(action, 'remove')
        backup = fullfile(fomconRoot, 'models', 'fod_original.slx');
        if ~exist(backup, 'file')
            error('VFOPID:FOMCON', 'No backup %s found; nothing to restore.', backup);
        end
        if bdIsLoaded('fod'), close_system('fod', 0); end
        copyfile(backup, libFile, 'f');
        fprintf('Restored the original FOMCON library from %s\n', backup);
        try, lb = LibraryBrowser.LibraryBrowser2; refresh(lb); catch, end
        return
    end

    for c = {'vfopid_sys_in'}
        if ~exist(c{1}, 'file')
            error('VFOPID:FOMCON', '%s.m is not on the path. Run vfopid_install first.', c{1});
        end
    end

    backup = fullfile(fomconRoot, 'models', 'fod_original.slx');
    if ~exist(backup, 'file')
        if bdIsLoaded('fod'), close_system('fod', 0); end
        copyfile(libFile, backup);
        fprintf('Saved the original library as %s\n', backup);
    end

    lib = 'fod';
    load_system(libFile);
    set_param(lib, 'Lock', 'off');

    nameC = sprintf('Variable-order\nFOPID controller');
    nameT = sprintf('VFOPID NN\ntuner');
    old = {nameC, nameT, 'Variable-order FOPID', 'VFOPID NN tuner'};   % also blocks of older versions
    for i = 1:numel(old)
        b = [lib '/' old{i}];
        if getSimulinkBlockHandle(b) > 0, delete_block(b); end
    end

    % FOMCON grid: columns at x = 70, 185, 295, blocks 45 wide; new row below
    blks = find_system(lib, 'SearchDepth', 1, 'Type', 'Block');
    bottom = 0;
    for i = 1:numel(blks)
        p = get_param(blks{i}, 'Position');
        bottom = max(bottom, p(4));
    end
    y0 = bottom + 60;

    %% Variable-order FOPID controller ------------------------------------
    bC = [lib '/' nameC];
    add_block('built-in/Subsystem', bC, 'Position', [70 y0 115 y0+110]);
    inC = {'e', 'Kp', 'Ki', 'Kd', 'lambda', 'mu'};
    for k = 1:6
        add_block('built-in/Inport', [bC '/' inC{k}], 'Position', [25 20+40*k 55 34+40*k]);
    end
    add_block('simulink/User-Defined Functions/MATLAB System', [bC '/VFOPID'], ...
        'System', 'vfopid_sys_in', 'Position', [140 45 260 295]);
    set_param([bC '/VFOPID'], 'Ts', 'Ts', 'Memory', 'Memory', 'UMin', 'UMin', 'UMax', 'UMax');
    add_block('built-in/Outport', [bC '/u'], 'Position', [320 163 350 177]);
    for k = 1:6
        add_line(bC, [inC{k} '/1'], sprintf('VFOPID/%d', k));
    end
    add_line(bC, 'VFOPID/1', 'u/1');

    m = Simulink.Mask.create(bC);
    m.Type = 'Variable-order Fractional PID';
    m.Description = sprintf(['Variable-order fractional PID with gains and orders as input ' ...
        'signals:\n\nu = Kp*e + Ki*D^{-lambda(t)} e + Kd*D^{mu(t)} e\n\n' ...
        'Grunwald-Letnikov definition at sample time Ts (order taken at the ' ...
        'current time), memory of the last L = Memory samples. With constant ' ...
        'inputs this is the fractional PID PI^{lambda}D^{mu}.']);
    m.Help = m.Description;
    m.Display = sprintf(['port_label(''input'',1,''e'');\n' ...
        'port_label(''input'',2,''K_p'',''texmode'',''on'');\n' ...
        'port_label(''input'',3,''K_i'',''texmode'',''on'');\n' ...
        'port_label(''input'',4,''K_d'',''texmode'',''on'');\n' ...
        'port_label(''input'',5,''\\lambda'',''texmode'',''on'');\n' ...
        'port_label(''input'',6,''\\mu'',''texmode'',''on'');\n' ...
        'port_label(''output'',1,'''');\n' ...
        'disp(''PI^{\\lambda(t)}D^{\\mu(t)}'', ''texmode'', ''on'');']);
    m.addParameter('Type', 'edit', 'Name', 'Ts',     'Prompt', 'Sample time Ts [s]', 'Value', '0.01', 'Tunable', 'off');
    m.addParameter('Type', 'edit', 'Name', 'Memory', 'Prompt', 'GL memory length L [samples]', 'Value', '2000', 'Tunable', 'off');
    m.addParameter('Type', 'edit', 'Name', 'UMin',   'Prompt', 'Lower output limit', 'Value', '-Inf');
    m.addParameter('Type', 'edit', 'Name', 'UMax',   'Prompt', 'Upper output limit', 'Value', 'Inf');

    ports = get_param([bC '/VFOPID'], 'Ports');
    if ports(1) ~= 6
        error('VFOPID:FOMCON', 'The VFOPID block has %d inputs instead of 6.', ports(1));
    end

    save_system(lib);
    close_system(lib, 0);
    fprintf('Added "%s" to %s\n', strrep(nameC, newline, ' '), libFile);
    try   % refresh the Library Browser
        lb = LibraryBrowser.LibraryBrowser2;
        refresh(lb);
    catch
    end
end
