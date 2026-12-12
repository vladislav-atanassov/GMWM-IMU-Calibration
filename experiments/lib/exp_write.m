function exp_write(file, T)
% Use the report's precision and leave unavailable estimates blank.
for c = 1:width(T)
    if isnumeric(T.(c))
        values = T.(c);
        formatted = compose("%.10g", values);
        formatted(isnan(values)) = "";
        T.(c) = formatted;
    end
end
writetable(T, fullfile(getenv("EXP_OUT"), file));
end
