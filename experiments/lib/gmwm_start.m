function candidate = gmwm_start(~, ~, ~, types)
% E01 passes this to gmwm_fit. With deterministic starts, only the order varies.
n = nnz(types == "AR1");
walk = types(end) == "RW";
expected = ["WN" repmat("AR1",1,n) repmat("RW",1,double(walk))];
assert(isequal(types, expected), "Expected WN, AR1 terms, then optional RW");
candidate = [n walk];
end
