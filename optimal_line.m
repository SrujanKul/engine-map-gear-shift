function [N_opt, T_opt] = optimal_line(eng)
% operating point with the lowest fuel rate at each power, 20% torque reserve
rpm = eng.BSFC.RPM;
w   = rpm*2*pi/60;
P   = linspace(1000, 0.8*eng.max_power, 100);
for i = 1:numel(P)
    T = P(i)./w;
    fuel = inf(size(rpm));
    for j = 1:numel(rpm)
        if T(j) <= 0.8*eng.T_max.T_max(j)
            fuel(j) = interp2(eng.BSFC.T, rpm, eng.BSFC.fuel_rate, T(j), rpm(j));
        end
    end
    [~, k] = min(fuel);
    N_opt(i) = rpm(k);
    T_opt(i) = T(k);
end
end
