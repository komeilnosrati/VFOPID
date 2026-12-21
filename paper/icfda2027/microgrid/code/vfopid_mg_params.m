function P = vfopid_mg_params()
%VFOPID_MG_PARAMS Parameters of the isolated microgrid and its scenario.
%
%   Low-inertia isolated microgrid, load-frequency control with an
%   energy storage system (ESS) used for virtual inertia. Values follow
%   the user's FOPID/NNFOPID Simulink models and State.m.
%
%   Frequency deviation (swing equation, p.u.):
%       2H dDf/dt = Pm + Pres + Pess - PL - D*Df
%   Thermal unit:   primary droop -Df/R, secondary integral -Kt*int(Df),
%                   governor 1/(Tg s+1) -> dead band -> limiter ->
%                   turbine 1/(Tt s+1) -> Pm
%   Renewables:     RES1 1/(Twt s+1) (switched on at t = TresOn),
%                   RES2 1/(Tpv s+1) (switched off at t = TresOff)
%   ESS:            u (from the controller) -> 1/(Tvi s+1) -> +-EssMax -> Pess
%   Controller:     VFOPID on e = 0 - Df, output u = ESS power command
%
%   Edit the values here (or change the returned struct) to try other cases.
%
%   See also: vfopid_mg_scenario, vfopid_mg_sim

    % --- plant ----------------------------------------------------------
    P.H      = 0.083;   % inertia constant [s]
    P.D      = 0.015;   % load damping [p.u./Hz]
    P.R      = 2.4;     % droop [Hz/p.u.]
    P.Kt     = 0.05;    % secondary (AGC) integral gain
    P.Tg     = 0.1;     % governor time constant [s]
    P.Tt     = 0.4;     % turbine time constant [s]
    P.DeadBand = 0.12;  % governor dead band ("GRC" block) [p.u.]
    P.GovMax = 0.5;     % governor output limit [p.u.]
    P.Twt    = 1.5;     % RES1 (wind) time constant [s]
    P.Tpv    = 1.85;    % RES2 (solar) time constant [s]
    P.Tvi    = 10;      % ESS time constant [s]
    P.EssMax = 0.25;    % ESS power limit [p.u.]

    % --- scenario (disturbances) ------------------------------------------
    P.Tf      = 1000;   % episode length [s]
    P.Seed    = 1;      % random seed of the scenario
    P.ResLoad = [0.15 0.20 50];   % residential load: [min max period]
    P.IndLoad = [0.25 0.30 50];   % industrial load:  [min max period]
    P.LoadNoise = [0.01 2];       % load fluctuation: [amplitude period]
    P.Res1    = [0.04 0.08 20];   % RES1 power: [min max period]
    P.Res2    = [0.05 0.09 10];   % RES2 power: [min max period]
    P.ResNoise = [0.01 1];        % RES fluctuation: [amplitude period]
    P.TresOn  = 300;    % RES1 connected at this time [s]
    P.TresOff = 700;    % RES2 disconnected at this time [s]

    % --- simulation and controller --------------------------------------
    P.Ts     = 0.02;    % controller sample time and plant step [s]
    P.Memory = 500;     % GL memory length [samples] (= 10 s)
    P.ULim   = [-1 1];  % controller output limit [p.u.]
end
