function eng = engine_map()
% 1.7 L naturally aspirated SI engine, torque and fuel from a manifold pressure sweep
d = load('data/Fall2026_Part_3.mat');
veRPM = double(d.vol_eff_RPM(1,:));
veMAP = double(d.vol_eff_MAP_in_Pa(:,1));
thRPM = double(d.Thermo_eff_RPM(1,:));
thAir = d.Thermo_eff_cyl_air_in_kg(:,1);

bore   = 0.082;
stroke = 0.082;
Vd  = pi/4*bore^2*stroke;       % one cylinder
rpm = 500:100:6500;
MAP = 0:5000:100000;
Tq  = 0:2:160;

T    = zeros(numel(MAP), numel(rpm));
fuel = zeros(numel(rpm), numel(Tq));
for j = 1:numel(rpm)
    N = rpm(j);
    FMEP = 0.97 + 0.15*(N/1000) + 0.05*(N/1000)^2;
    mf = zeros(numel(MAP), 1);
    for i = 1:numel(MAP)
        VE     = interp2(veRPM, veMAP, d.vol_eff, N, MAP(i));
        m_air  = VE*MAP(i)/(287*320)*Vd;
        m_fuel = m_air/14.6;
        eta    = interp2(thRPM, thAir, d.Thermo_eff, N, m_air);
        mdot   = 4*(m_air + m_fuel)*N/120;
        p_exh  = 97708 + 7.06e4*mdot - 3.826e4*mdot^2;
        BMEP   = eta*m_fuel*44e6/Vd/1e5 + (MAP(i) - p_exh)/1e5 - FMEP;
        T(i,j) = 4*BMEP*1e5*Vd/(4*pi);
        mf(i)  = 4*m_fuel*N/120;
    end
    ok = T(:,j) > 0;
    fuel(j,:) = interp1(T(ok,j), mf(ok), Tq, 'linear', 'extrap');
end
w = rpm*2*pi/60;
bsfc = fuel./(w'*Tq)*3.6e9;     % g/kWh
bsfc(:,1) = NaN;
bsfc(Tq > T(end,:)') = NaN;

eng.rpm_idle    = rpm(1);
eng.rpm_redline = rpm(end);
eng.inertia     = 0.05;
eng.acc_torque  = 10;
eng.max_power   = max(T(end,:).*w);
eng.T_max.RPM   = rpm;
eng.T_max.T_max = T(end,:);
eng.T_min.RPM   = rpm;
eng.T_min.T_min = T(1,:);
eng.BSFC.RPM  = rpm;
eng.BSFC.T    = Tq;
eng.BSFC.BSFC = bsfc;
eng.BSFC.fuel_rate = fuel;      % kg/s
end
