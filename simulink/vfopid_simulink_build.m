function vfopid_simulink_build()
%VFOPID_SIMULINK_BUILD Create the VFOPID Simulink library and demo models.
%
%   Run once (Simulink required). It creates, in this folder:
%     vfopid_lib.slx       - library: "VFOPID" (inputs e, Kp, Ki, Kd,
%                            lambda, mu; output u)
%     vfopid_demo.slx      - closed loop with constant gains/orders
%     vfopid_demo_var.slx  - closed loop with time- and error-dependent
%                            orders fed into the block as signals
%   After this the block also shows in the Simulink Library Browser
%   under "VFOPID Toolbox" (refresh the browser if needed).
%
%   See also: vfopid_sys_in, vfopid_simulink_check

    here = fileparts(mfilename('fullpath'));
    root = fileparts(here);
    addpath(here, root);

    %% Library ------------------------------------------------------------
    lib = 'vfopid_lib';
    closeif(lib);
    new_system(lib, 'Library');
    % Main block: six inputs e, Kp, Ki, Kd, lambda, mu
    blk = [lib '/VFOPID'];
    add_block('simulink/User-Defined Functions/MATLAB System', blk, ...
        'System', 'vfopid_sys_in', 'Position', [100 60 230 240]);
    set_param(blk, 'Description', ['Variable-order fractional PID. Inputs: e, Kp, Ki, Kd, ' ...
        'lambda, mu. Output: u = Kp e + Ki D^(-lambda) e + Kd D^mu e.']);
    ports = get_param(blk, 'Ports');
    if ports(1) ~= 6
        error('VFOPID:Build', ['The VFOPID block has %d input ports instead of 6. ' ...
            'Make sure vfopid_sys_in.m is on the MATLAB path.'], ports(1));
    end
    try
        set_param(lib, 'EnableLBRepository', 'on');   % R2016b+
    catch
    end
    save_system(lib, fullfile(here, [lib '.slx']));
    load_system(lib);
    try   % refresh the Library Browser so the block shows at once
        lb = LibraryBrowser.LibraryBrowser2;
        refresh(lb);
    catch
    end

    %% Demo 1: constant gains and orders fed by Constant blocks
    % (replace the Constant blocks by your online tuner)
    mdl = 'vfopid_demo';
    closeif(mdl);
    new_system(mdl);
    add_block('simulink/Sources/Step', [mdl '/r'], ...
        'Time', '0', 'Before', '0', 'After', '1', 'Position', [30 95 60 125]);
    add_block('simulink/Math Operations/Sum', [mdl '/Sum'], ...
        'Inputs', '|+-', 'Position', [100 100 120 120]);
    add_block([lib '/VFOPID'], [mdl '/VFOPID'], 'Position', [200 60 300 240]);
    set_param([mdl '/VFOPID'], 'Ts', '0.01', 'Memory', '1000');
    vals = {'Kp', '2'; 'Ki', '1'; 'Kd', '0.5'; 'lambda', '0.9'; 'mu', '0.6'};
    for i = 1:5
        y0 = 95 + 30*i;
        add_block('simulink/Sources/Constant', [mdl '/' vals{i,1}], ...
            'Value', vals{i,2}, 'Position', [120 y0 160 y0+20]);
    end
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Plant'], ...
        'Numerator', '1', 'Denominator', 'conv([1 1], conv([0.5 1], [0.2 1]))', ...
        'Position', [310 90 430 130]);
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], ...
        'Inputs', '2', 'Position', [490 85 495 135]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'Position', [530 95 560 125]);
    add_block('simulink/Sinks/To Workspace', [mdl '/y_out'], ...
        'VariableName', 'y_out', 'SaveFormat', 'Timeseries', 'Position', [490 160 550 180]);
    add_block('simulink/Sinks/To Workspace', [mdl '/u_out'], ...
        'VariableName', 'u_out', 'SaveFormat', 'Timeseries', 'Position', [310 160 370 180]);
    add_line(mdl, 'r/1', 'Sum/1');
    add_line(mdl, 'Sum/1', 'VFOPID/1', 'autorouting', 'on');
    for i = 1:5
        add_line(mdl, [vals{i,1} '/1'], sprintf('VFOPID/%d', i+1), 'autorouting', 'on');
    end
    add_line(mdl, 'VFOPID/1', 'Plant/1', 'autorouting', 'on');
    add_line(mdl, 'VFOPID/1', 'u_out/1', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'Mux/2');
    add_line(mdl, 'r/1', 'Mux/1', 'autorouting', 'on');
    add_line(mdl, 'Mux/1', 'Scope/1');
    add_line(mdl, 'Plant/1', 'y_out/1', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'Sum/2', 'autorouting', 'on');
    set_param(mdl, 'StopTime', '10', 'Solver', 'ode45', 'MaxStep', '0.001');
    save_system(mdl, fullfile(here, [mdl '.slx']));

    %% Demo 2: variable orders as signals ----------------------------------
    % lambda(t) = 0.8 + 0.4*exp(-t/2),  mu(e) = 0.5 + 0.3*min(|e|,1)
    mdl = 'vfopid_demo_var';
    closeif(mdl);
    new_system(mdl);
    add_block('simulink/Sources/Step', [mdl '/r'], ...
        'Time', '0', 'Before', '0', 'After', '1', 'Position', [30 95 60 125]);
    add_block('simulink/Math Operations/Sum', [mdl '/Sum'], ...
        'Inputs', '|+-', 'Position', [100 100 120 120]);
    add_block([lib '/VFOPID'], [mdl '/VFOPID'], ...
        'Position', [300 70 400 250]);
    set_param([mdl '/VFOPID'], 'Ts', '0.01', 'Memory', '1000');
    add_block('simulink/Sources/Constant', [mdl '/Kp'], 'Value', '2',   'Position', [200 120 230 140]);
    add_block('simulink/Sources/Constant', [mdl '/Ki'], 'Value', '1',   'Position', [200 150 230 170]);
    add_block('simulink/Sources/Constant', [mdl '/Kd'], 'Value', '0.5', 'Position', [200 180 230 200]);
    add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [100 200 120 220]);
    add_block('simulink/User-Defined Functions/Fcn', [mdl '/lambda(t)'], ...
        'Expr', '0.8 + 0.4*exp(-u/2)', 'Position', [150 205 240 225]);
    add_block('simulink/User-Defined Functions/Fcn', [mdl '/mu(e)'], ...
        'Expr', '0.5 + 0.3*min(abs(u),1)', 'Position', [150 240 240 260]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Plant'], ...
        'Numerator', '1', 'Denominator', 'conv([1 1], conv([0.5 1], [0.2 1]))', ...
        'Position', [450 140 570 180]);
    add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], ...
        'Inputs', '2', 'Position', [620 135 625 185]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], 'Position', [660 145 690 175]);
    add_block('simulink/Signal Routing/Mux', [mdl '/MuxOrders'], ...
        'Inputs', '2', 'Position', [300 300 305 340]);
    add_block('simulink/Sinks/Scope', [mdl '/Orders'], 'Position', [340 305 370 335]);
    add_line(mdl, 'r/1', 'Sum/1');
    add_line(mdl, 'Sum/1', 'VFOPID/1', 'autorouting', 'on');
    add_line(mdl, 'Kp/1', 'VFOPID/2');
    add_line(mdl, 'Ki/1', 'VFOPID/3');
    add_line(mdl, 'Kd/1', 'VFOPID/4');
    add_line(mdl, 'Clock/1', 'lambda(t)/1');
    add_line(mdl, 'lambda(t)/1', 'VFOPID/5', 'autorouting', 'on');
    add_line(mdl, 'Sum/1', 'mu(e)/1', 'autorouting', 'on');
    add_line(mdl, 'mu(e)/1', 'VFOPID/6', 'autorouting', 'on');
    add_line(mdl, 'lambda(t)/1', 'MuxOrders/1', 'autorouting', 'on');
    add_line(mdl, 'mu(e)/1', 'MuxOrders/2', 'autorouting', 'on');
    add_line(mdl, 'MuxOrders/1', 'Orders/1');
    add_line(mdl, 'VFOPID/1', 'Plant/1', 'autorouting', 'on');
    add_line(mdl, 'Plant/1', 'Mux/2');
    add_line(mdl, 'r/1', 'Mux/1', 'autorouting', 'on');
    add_line(mdl, 'Mux/1', 'Scope/1');
    add_line(mdl, 'Plant/1', 'Sum/2', 'autorouting', 'on');
    add_block('simulink/Sinks/To Workspace', [mdl '/y_out'], ...
        'VariableName', 'y_out', 'SaveFormat', 'Timeseries', 'Position', [620 220 680 240]);
    add_line(mdl, 'Plant/1', 'y_out/1', 'autorouting', 'on');
    set_param(mdl, 'StopTime', '10', 'Solver', 'ode45', 'MaxStep', '0.001');
    save_system(mdl, fullfile(here, [mdl '.slx']));

    fprintf('Created vfopid_lib.slx, vfopid_demo.slx and vfopid_demo_var.slx in\n  %s\n', here);
    fprintf('Open a demo with:  open_system(''vfopid_demo'')\n');
    fprintf('Check it against vfopid_sim with:  vfopid_simulink_check\n');
end

function closeif(name)
    if bdIsLoaded(name)
        close_system(name, 0);
    end
    f = which([name '.slx']);
    if ~isempty(f)
        delete(f);
    end
end
