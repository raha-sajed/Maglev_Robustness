function [xi, z, mu_e, mu_s] = afsmc_fuzzy_basis(e, s, cfg)
%AFSMC_FUZZY_BASIS Normalized 3x3 Gaussian fuzzy basis.
%
% Inputs
%   e   Position error, m
%   s   Sliding variable, m/s
%   cfg Structure containing:
%       .e_scale
%       .s_scale
%       .centers     [1x3]
%       .mf_sigma
%
% Outputs
%   xi    [9x1] normalized product-rule strengths
%   z     [2x1] clipped normalized inputs
%   mu_e  [3x1] error memberships
%   mu_s  [3x1] sliding-variable memberships

%#codegen

z_e = min(max(e/cfg.e_scale, -1), 1);
z_s = min(max(s/cfg.s_scale, -1), 1);
z = [z_e; z_s];

mu_e = zeros(3,1);
mu_s = zeros(3,1);

for j = 1:3
    mu_e(j) = exp(-0.5*((z_e-cfg.centers(j))/cfg.mf_sigma)^2);
    mu_s(j) = exp(-0.5*((z_s-cfg.centers(j))/cfg.mf_sigma)^2);
end

w = zeros(9,1);
index = 1;
for p = 1:3
    for q = 1:3
        w(index) = mu_e(p)*mu_s(q);
        index = index + 1;
    end
end

sum_w = sum(w);
if sum_w <= eps
    xi = ones(9,1)/9;
else
    xi = w/sum_w;
end

end
