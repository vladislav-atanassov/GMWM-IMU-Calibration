function P = gyro_parameters(model, walk, radius)
% Parameter rows for the experiment CSVs, including fitted zeros.
n = numel(model.tc);
term = ["WN", repelem("GM" + (1:n), 2), "RW"].';
parameter = ["density", repmat(["tc" "std"], 1, n), "K"].';
unit = ["mdps/sqrt(Hz)", repmat(["s" "mdps"], 1, n), "mdps/sqrt(s)"].';
gm = [model.tc; model.std];
value = [model.density; gm(:); model.K];
P = table(term, parameter, value, unit);
if nargin == 3
    P.ci_low = value .* exp(-radius);
    P.ci_high = value .* exp(radius);
end
if ~walk
    P(end,:) = [];
end
end
