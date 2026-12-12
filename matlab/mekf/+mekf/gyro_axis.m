function p = gyro_axis(params, axisName)
% One gyro axis's noise profile, as gyro_model takes it, from a params.csv table: the
% white noise density, every Gauss-Markov term, and the random walk. A missing term is zero.
rows = params(params.sensor == "gyro" & params.axis == axisName, :);
value = @(term, parameter) rows.value(rows.term == term & rows.parameter == parameter);
p.density = sum(value("WN", "density"));
terms = unique(rows.term(startsWith(rows.term, "GM"))).';
p.tc = arrayfun(@(t) value(t, "tc"), terms);
p.std = arrayfun(@(t) value(t, "std"), terms);
p.K = sum(value("RW", "K"));
assert(~isempty(rows), "No gyro %s rows", axisName);
end
