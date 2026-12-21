function vfopid_install(varargin)
%VFOPID_INSTALL Install the VFOPID toolbox.
%
%   Usage: VFOPID_INSTALL                    add the toolbox to the path for
%                                            this MATLAB session
%          VFOPID_INSTALL('save')            ... and save the path, so the
%                                            toolbox loads in every session
%          VFOPID_INSTALL('fomcon')          ... and add the VFOPID block to
%                                            FOMCON's Simulink library
%          VFOPID_INSTALL('save', 'fomcon')  both
%
%   Without 'fomcon' and with Simulink installed, the stand-alone library
%   simulink/vfopid_lib.slx is built on first use; it shows in the Library
%   Browser as "VFOPID Toolbox". With 'fomcon' the same block also appears
%   inside "FOMCON Toolbox" (see docs/FOMCON_INTEGRATION.md).
%
%   See also: vfracpid, vfopid_add_to_fomcon, run_all_tests

    opts = lower(varargin);
    root = fileparts(mfilename('fullpath'));
    addpath(root, fullfile(root, 'simulink'), ...
        fullfile(root, 'examples'), fullfile(root, 'tests'), ...
        fullfile(root, 'fomcon'));
    fprintf('VFOPID %s added to the path: %s\n', vfopid_version(), root);

    if isempty(which('fracpid'))
        fprintf(['FOMCON was not found on the path. The control law, the Simulink block ' ...
            'and the tests work without it;\nfrozen(), fotf plants and the FOMCON library ' ...
            'need FOMCON (https://github.com/AlekseiTepljakov/fomcon-matlab).\n']);
    end

    isOctave = exist('OCTAVE_VERSION', 'builtin') > 0;
    hasSimulink = ~isOctave && exist('new_system', 'file') > 0;
    if hasSimulink && ~exist(fullfile(root, 'simulink', 'vfopid_lib.slx'), 'file')
        vfopid_simulink_build;
    end
    if any(strcmp(opts, 'fomcon'))
        if ~hasSimulink
            error('VFOPID:Install', 'Adding the block to FOMCON needs Simulink.');
        end
        vfopid_add_to_fomcon;
    end

    if any(strcmp(opts, 'save'))
        if savepath ~= 0
            warning('VFOPID:SavePath', ['Could not save the path (no write access to ' ...
                'pathdef.m). Start MATLAB as administrator, or add this line to ' ...
                'your startup.m:\n  run(''%s'')'], fullfile(root, 'vfopid_install.m'));
        else
            fprintf('Path saved: VFOPID loads in every MATLAB session.\n');
        end
    end

    if hasSimulink
        try
            lb = LibraryBrowser.LibraryBrowser2;
            refresh(lb);
        catch
        end
    end
    fprintf('Try:  vfopid_quickstart, run_all_tests, vfopid_example\n');
end
