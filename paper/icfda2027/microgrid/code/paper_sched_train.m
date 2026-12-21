function [T, hist] = paper_sched_train(theta0, file, objfun, seed, pid, z0, Cin)
%PAPER_SCHED_TRAIN Two-stage training of the NN tuner of the VFOPID.
%   Same scheme as the two-stage training of the NN-LQR tuner:
%   Stage 1  stochastic RL search (SRL): rounds of random candidates around the
%            centre; the centre moves to the best so far, the spread shrinks.
%   Stage 2  SPSA gradient ascent on the episode reward J:
%            g = [J(z+c D) - J(z-c D)]/(2c) * D,  D_i = +-1,  z <- z + a g,
%            with a step limit and a blocking rule.
%   Start z = 0 = fixed design THETA0; the best z seen is kept, so the result
%   is never below the fixed design on the training episodes.
%   Z0 (optional) continues from an earlier result (hist.z); CIN overrides
%   fields of the settings C.
%   OBJFUN(T) returns J (default: paper_sched_obj on episodes 101..103).
    if nargin < 3 || isempty(objfun), objfun = @(T) paper_sched_obj(T, 101:104, 2000); end
    if nargin < 4 || isempty(seed), seed = 1; end
    if nargin < 5, pid = false; end     % true: NN-PID (orders fixed at 1)
    rand('seed', seed); randn('seed', seed); %#ok<RAND>
    C = struct('srl_rounds', 2, 'srl_pop', 10, 'srl_shrink', 0.8, 'spsa_iter', 32, 'spsa_c', 0.3, ...
               'spsa_step0', 0.3, 'spsa_A', 3, 'spsa_maxstep', 0.5, 'spsa_block', 0.02);
    if nargin >= 7 && ~isempty(Cin), fn = fieldnames(Cin); for i = 1:numel(fn), C.(fn{i}) = Cin.(fn{i}); end, end
    nc = 0; if isfield(C, 'nc'), nc = C.nc; end
    T0 = paper_sched('init', theta0, pid, nc); n = 5 * T0.nh + 10 + 5 * nc;
    zbest = zeros(n, 1); if nargin >= 6 && ~isempty(z0), zbest = [z0(:); zeros(n - numel(z0), 1)]; end; Jbest = -inf; neval = 0; tlog = zeros(0, 4);
    function Jv = Jlog(z, stage)
        Jv = objfun(paper_sched('set', T0, z)); neval = neval + 1;
        if Jv > Jbest, Jbest = Jv; zbest = z; end
        tlog(end+1, :) = [neval, Jv, Jbest, stage];
        T = paper_sched('set', T0, zbest); hist = struct('log', tlog, 'z', zbest); %#ok<NASGU>
        save('-v7', file, 'T', 'hist');
    end
    J0 = Jlog(zbest, 0); out('start: J %.4f\n', J0);
    zc = zbest; s = 1; if isfield(C, 'srl_s0'), s = C.srl_s0; end
    for rd = 1:C.srl_rounds
        for k = 1:C.srl_pop
            dz = s * randn(n, 1);
            if isfield(C, 'srl_mask'), dz(~C.srl_mask) = 0; end   % search only some parameters
            Jk = Jlog(zc + dz, 1);
            out('stage 1 round %d cand %2d: J %.4f | best %.4f\n', rd, k, Jk, Jbest);
        end
        zc = zbest; s = C.srl_shrink * s;
    end
    z = zbest; Jcur = Jbest; a = [];
    for k = 1:C.spsa_iter
        ck = C.spsa_c / k^0.101;
        D = 2 * (rand(n, 1) > 0.5) - 1;
        Jp = Jlog(z + ck * D, 2); Jm = Jlog(z - ck * D, 2);
        g = (Jp - Jm) / (2 * ck) * D;
        if isempty(a), a = C.spsa_step0 * (1 + C.spsa_A)^0.602 / max(mean(abs(g)), 1e-6); end
        dz = max(min(a / (k + C.spsa_A)^0.602 * g, C.spsa_maxstep), -C.spsa_maxstep);
        Jn = Jlog(z + dz, 2);
        acc = Jn >= Jcur - C.spsa_block;
        if acc, z = z + dz; Jcur = Jn; end
        out('stage 2 %2d/%d: J+ %.4f J- %.4f new %.4f (%d) | current %.4f best %.4f\n', ...
            k, C.spsa_iter, Jp, Jm, Jn, acc, Jcur, Jbest);
    end
    T = paper_sched('set', T0, zbest); hist = struct('log', tlog, 'z', zbest);
    save('-v7', file, 'T', 'hist');
end

function out(varargin)
    fprintf(varargin{:});
    if exist('OCTAVE_VERSION', 'builtin'), fflush(stdout); end
end
