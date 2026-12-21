function [J, Jk] = paper_sched_obj(T, cases, L)
%PAPER_SCHED_OBJ Training objective of the two-stage tuner: minus the mean
%   whole-run IAE of the tuner T over the episodes CASES (see paper_mg_case).
    Jk = zeros(1, numel(cases));
    for i = 1:numel(cases)
        [P, S] = paper_mg_case(cases(i), L);
        R = paper_mg_sim_sched(P, S, T); Jk(i) = -R.IAE;
    end
    J = mean(Jk);
end
