function metrics(mode, results, P)
% METRICS Unified metrics dispatcher
% mode: 'static' | 'dynamic'
switch lower(mode)
    case 'static',  metrics_static_impl(results, P);
    case 'dynamic', metrics_dynamic_impl(results, P);
    otherwise, error('metrics:UnknownMode', 'Unknown mode: %s', mode);
end
end

function metrics_static_impl(results, P)
fapf = P.fapf; tr = P.tracker;
fprintf('\n========================================\n');
fprintf('   METRICAS: MODULO ESTATICO\n');
fprintf('========================================\n');
r = results.E2;
fprintf('\n--- E2: Obstaculo estatico ---\n');
if isfield(r, 'rho_min_qr') && any(r.rho_min_qr > 0)
    rho_safety = r.rho_min_qr;
    fprintf('min(rho_min_qr) [real] = %.4f m  (d_s = %.4f m)\n', ...
        min(rho_safety), fapf.d_s);
    fprintf('  Margen sobre d_s      = %+.4f m\n', min(rho_safety) - fapf.d_s);
else
    rho_safety = r.rho_min;
    fprintf('min(rho_min) [nominal] = %.4f m  (d_s = %.4f m)\n', ...
        min(rho_safety), fapf.d_s);
end
fprintf('max(||Delta_q||)       = %.4f rad\n', max(r.norm_Delta_q));
fprintf('max(|tau|)             = %.4f N.m\n', max(abs(r.tau(:))));
fprintf('max(escape_mag)        = %.4f rad\n', max(r.escape_mag));
fprintf('\n  Saturacion por junta:\n');
sat_total = 0;
for i = 1:4
    sat_i = sum(abs(r.tau(i,:)) >= tr.tau_max(i) - 1e-6);
    sat_total = sat_total + sat_i;
    fprintf('    tau_%d: %.2f%%  (max %.2f / lim %.2f N.m)\n', ...
        i, 100*sat_i/length(r.t), max(abs(r.tau(i,:))), tr.tau_max(i));
end
fprintf('  Saturacion total: %.2f%%\n', 100*sat_total/(4*length(r.t)));
if min(rho_safety) > fapf.d_s
    fprintf('\n  Seguridad: OK (margen %+.4f m)\n', min(rho_safety) - fapf.d_s);
else
    fprintf('\n  Seguridad: FALLA (min = %.4f < d_s = %.4f)\n', ...
        min(rho_safety), fapf.d_s);
end
r5 = results.E5;
n_act = sum(diff(r5.flag) > 0);
n_des = sum(diff(r5.flag) < 0);
fprintf('\n--- E5: Histeresis ---\n');
fprintf('Activaciones: %d, Desactivaciones: %d\n', n_act, n_des);
r7 = results.E7;
fprintf('\n--- E7: Saturacion ---\n');
if isfield(r7, 'pct_sat')
    fprintf('Porcentaje saturado: %.2f%%\n', r7.pct_sat);
end
fprintf('\n========================================\n');
end

function metrics_dynamic_impl(results, P)
fapf = P.fapf; tr = P.tracker;
fprintf('\n========================================\n');
fprintf('   METRICAS: MODULO DINAMICO\n');
fprintf('========================================\n');
fprintf('\n--- E3: 1 obstaculo movil ---\n');
print_metrics_dyn(results.E3, P, tr);
fprintf('\n--- E4: 2 obstaculos moviles ---\n');
print_metrics_dyn(results.E4, P, tr);
fprintf('\n--- E4c: E3 + corriente en [%.0f, %.0f] s ---\n', ...
    results.E4_current.t_start, results.E4_current.t_end);
print_metrics_dyn(results.E4_current, P, tr);
r3 = results.E3; r4c = results.E4_current;
fprintf('\n========================================\n');
fprintf('   COMPARATIVA E3 vs E4c (efecto de corriente)\n');
fprintf('========================================\n');
e_no = r3.q_r - r3.q; e_yes = r4c.q_r - r4c.q;
rmse_no = sqrt(mean(e_no(:).^2));
rmse_yes = sqrt(mean(e_yes(:).^2));
fprintf('%-32s | %-12s | %-12s\n', 'Metrica','E3 (sin corr.)','E4c (con corr.)');
fprintf('---------------------------------|--------------|--------------\n');
fprintf('%-32s | %12.4f | %12.4f\n','RMSE tracking [rad]', rmse_no, rmse_yes);
fprintf('%-32s | %12.4f | %12.4f\n','min rho_qr (ref) [m]', min(r3.rho_min_qr), min(r4c.rho_min_qr));
fprintf('%-32s | %12.4f | %12.4f\n','min rho_q  (robot real) [m]', min(r3.rho_min_q), min(r4c.rho_min_q));
fprintf('%-32s | %12.4f | %12.4f\n','max|tau| [Nm]', max(abs(r3.tau(:))), max(abs(r4c.tau(:))));
fprintf('========================================\n');
fprintf('\n  d_s = %.4f m, r_obs = %.4f m\n', fapf.d_s, fapf.obs_radius);
rho_q_yes = min(r4c.rho_min_q);
if rho_q_yes > fapf.d_s
    fprintf('  [OK]   Robot real mantiene rho_q > d_s con corriente\n');
elseif rho_q_yes > fapf.obs_radius
    fprintf('  [WARN] Robot real viola d_s pero NO colisiona\n');
else
    fprintf('  [FAIL] Robot real COLISIONA con la corriente\n');
end
[min_val, idx_min] = min(r4c.rho_min_q);
fprintf('  Instante del minimo rho_min_q: t = %.2f s (rho = %.4f m)\n', ...
    r4c.t(idx_min), min_val);
end

function print_metrics_dyn(r, P, tr)
fapf = P.fapf;
fprintf('min(rho_min_qr) [ref]  = %.4f m\n', min(r.rho_min_qr));
fprintf('min(rho_min_q)  [real] = %.4f m\n', min(r.rho_min_q));
fprintf('max(||Delta_q||)       = %.4f rad\n', max(r.norm_Delta_q));
fprintf('max(|tau|)             = %.4f N m\n', max(abs(r.tau(:))));
fprintf('max(escape_mag)        = %.4f rad\n', max(r.escape_mag));
fprintf('RMSE tracking          = %.6f rad\n', sqrt(mean((r.q_r-r.q).^2, 'all')));
if isfield(r, 'v_current') && any(vecnorm(r.v_current, 2, 1) > 0)
    fprintf('Corriente maxima       = %.2f m/s\n', max(vecnorm(r.v_current, 2, 1)));
end
fprintf('\n  Saturacion por junta:\n');
for i = 1:4
    sat_i = sum(abs(r.tau(i,:)) >= tr.tau_max(i) - 1e-6);
    fprintf('    tau_%d: %.2f%%  (max %.2f / lim %.2f N m)\n', ...
        i, 100*sat_i/length(r.t), max(abs(r.tau(i,:))), tr.tau_max(i));
end
if min(r.rho_min_q) > fapf.d_s
    fprintf('  Seguridad (robot real): OK\n');
elseif min(r.rho_min_q) > fapf.obs_radius
    fprintf('  Seguridad (robot real): WARN\n');
else
    fprintf('  Seguridad (robot real): FAIL\n');
end
end
