function map = gear_map(eng, ratio, fd, r_whl)
% gear with the lowest fuel rate for every pedal position and speed
V     = 0:0.5:60;
pedal = 0:0.02:1;
rpm   = eng.BSFC.RPM;
gear  = ones(numel(pedal), numel(V));

for i = 1:numel(pedal)
    P = pedal(i)*eng.max_power;
    for j = 1:numel(V)
        fuel = inf(1, 6);
        P_av = zeros(1, 6);
        for g = 1:6
            w = V(j)/r_whl*ratio(g)*fd;
            N = w*60/(2*pi);
            if N < rpm(1) || N > rpm(end)
                continue
            end
            T_lim = interp1(rpm, eng.T_max.T_max, N);
            if g >= 2 && g <= 4
                T_lim = 0.8*T_lim;          % 20% torque reserve
            end
            P_av(g) = (T_lim - eng.acc_torque)*w;
            T = P/w + eng.acc_torque;
            if pedal(i) == 0
                fuel(g) = -g;               % coasting, highest gear
            elseif T <= T_lim
                fuel(g) = interp2(eng.BSFC.T, rpm, eng.BSFC.fuel_rate, T, N);
            end
        end
        [f, g] = min(fuel);
        if isinf(f)
            [~, g] = max(P_av);             % not enough torque in any gear
        end
        gear(i,j) = g;
    end
end
map.V     = V;
map.power = pedal*eng.max_power;
map.gear  = gear;
end
