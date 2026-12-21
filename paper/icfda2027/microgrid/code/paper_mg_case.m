function [P, S, win] = paper_mg_case(s, L, hp, delay)
%PAPER_MG_CASE Microgrid scenario of the paper.
%   [P, S, WIN] = PAPER_MG_CASE(K, L) returns parameters, signals and the
%   disturbance window (300-700 s) for GL memory L.
%   K = 1..7: test scenarios (Base, Profile A, Profile B, Low inertia,
%             Load step, Volatile RES, Small ESS).
%   DELAY (optional, seconds): communication delay of the ESS command inside
%             the window; it is also given to the tuner as context S.Ctx = delay/0.4.
%   K = 8: both renewable sources trip at 400 s and reconnect at 500 s; with
%             HP (percent) the inertia in the window is HP % of nominal.
%   K = 101..104: TRAINING episodes of the two-stage tuner; they use other
%             random profiles and other sizes than the test scenarios:
%             101 new profile (seed 2001)
%             102 new profile (seed 2002) + load step 0.10
%             103 new profile (seed 2003) + ESS limit 0.12 + inertia x0.7
%             104 new profile (seed 2004) + renewables off during 450-560 s
    if nargin < 2 || isempty(L), L = 2000; end
    P = vfopid_mg_params(); P.Memory = L; S = vfopid_mg_scenario(P);
    win = S.t >= 300 & S.t < 700; P0 = P;
    switch s
        case {2, 3, 101, 102, 103, 104}
            Q = P0;
            switch s, case 2, Q.Seed = 12345; case 3, Q.Seed = 987654; otherwise, Q.Seed = 1900 + s; end
            Sn = vfopid_mg_scenario(Q);
            S.PL(win) = Sn.PL(win); S.W1(win) = Sn.W1(win); S.W2(win) = Sn.W2(win);
            if s == 102, S.PL(win) = S.PL(win) + 0.10; end
            if s == 104     % renewable trip at other times than test scenario 8
                trip = S.t >= 450 & S.t < 560; S.W1(trip) = 0; S.W2(trip) = 0;
            end
            if s == 103
                S.EssMax = P0.EssMax * ones(size(S.t)); S.EssMax(win) = 0.12;
                S.H = P0.H * ones(size(S.t)); S.H(win) = 0.7 * P0.H;
            end
        case 8
            trip = S.t >= 400 & S.t < 500;
            S.W1(trip) = 0; S.W2(trip) = 0;
            if nargin > 2 && ~isempty(hp), S.H = P0.H * ones(size(S.t)); S.H(win) = P0.H * hp / 100; end
        case 4
            S.H = P0.H * ones(size(S.t)); S.H(win) = P0.H / 2;
        case 5
            S.PL(win) = S.PL(win) + 0.15;
        case 6
            Q = P0; Q.Res1(1:2) = 2 * Q.Res1(1:2); Q.Res2(1:2) = 2 * Q.Res2(1:2);
            Q.ResNoise(1) = 2 * Q.ResNoise(1);
            Sn = vfopid_mg_scenario(Q);
            S.W1(win) = Sn.W1(win); S.W2(win) = Sn.W2(win);
        case 7
            S.EssMax = P0.EssMax * ones(size(S.t)); S.EssMax(win) = 0.08;
    end
    if nargin > 3 && ~isempty(delay)
        S.Delay = zeros(size(S.t)); S.Delay(win) = round(delay / P.Ts);
        S.Ctx = S.Delay * P.Ts / 0.4;
    end
end
