function S = vfopid_mg_scenario(P)
%VFOPID_MG_SCENARIO Load and renewable power profiles of one episode.
%
%   Usage: S = VFOPID_MG_SCENARIO(P)
%
%   S fields (column vectors on the grid S.t = 0:P.Ts:P.Tf):
%     PL   - total load (residential + industrial + fluctuations)
%     W1   - RES1 power command (on after P.TresOn), before its 1/(Twt s+1)
%     W2   - RES2 power command (off after P.TresOff), before its 1/(Tpv s+1)
%
%   Random levels are held for their period and joined linearly, like the
%   Uniform Random Number + First Order Hold blocks of the original model.
%   A small built-in generator (Park-Miller) is used, so the scenario is
%   identical in every MATLAB version for the same P.Seed.

    t = (0:P.Ts:P.Tf).';
    seed = P.Seed;

    [res, seed] = profile(t, P.ResLoad(1), P.ResLoad(2), P.ResLoad(3), seed);
    [ind, seed] = profile(t, P.IndLoad(1), P.IndLoad(2), P.IndLoad(3), seed);
    [n1,  seed] = profile(t, -P.LoadNoise(1), P.LoadNoise(1), P.LoadNoise(2), seed);
    [n2,  seed] = profile(t, -P.LoadNoise(1), P.LoadNoise(1), P.LoadNoise(2), seed);
    [r1,  seed] = profile(t, P.Res1(1), P.Res1(2), P.Res1(3), seed);
    [r2,  seed] = profile(t, P.Res2(1), P.Res2(2), P.Res2(3), seed);
    [m1,  seed] = profile(t, -P.ResNoise(1), P.ResNoise(1), P.ResNoise(2), seed);
    [m2,  ~]    = profile(t, -P.ResNoise(1), P.ResNoise(1), P.ResNoise(2), seed);

    S.t  = t;
    S.PL = res + ind + n1 + n2;
    S.W1 = (r1 + m1) .* (t >= P.TresOn);
    S.W2 = (r2 + m2) .* (t <  P.TresOff);
end

function [v, seed] = profile(t, lo, hi, period, seed)
    % random level every PERIOD seconds, linear in between, starting at 0
    nk = ceil(t(end) / period) + 2;
    lev = zeros(nk, 1);
    for k = 1:nk
        seed = mod(16807 * seed, 2147483647);
        lev(k) = lo + (hi - lo) * seed / 2147483647;
    end
    tk = (0:nk).' * period;              % first-order-hold style: ramps in
    v  = interp1(tk, [0; lev], t, 'linear');
end
