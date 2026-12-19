function plots(mode, varargin)
% PLOTS Unified figure dispatcher
% mode: 'static' | 'dynamic' | 'pb_analyses' | 'monte_carlo' | 'stress_test'
switch lower(mode)
    case 'static',       plots_static_impl(varargin{:});
    case 'dynamic',      plots_dynamic_impl(varargin{:});
    case 'pb_analyses',  plots_pb_analyses_impl(varargin{:});
    case 'monte_carlo',  plots_monte_carlo_impl(varargin{:});
    case 'stress_test',  plots_stress_test_impl(varargin{:});
    otherwise, error('plots:UnknownMode','Unknown mode: %s',mode);
end
end

% ========================================================================
function plots_static_impl(results, P)
fapf = P.fapf; flt = P.filter; tr = P.tracker;
r = results.E2;
colores = {[0 0.45 0.74],[0.85 0.33 0.10],[0.93 0.69 0.13],[0.49 0.18 0.56]};
ws_radius = P.robot.L(1) + sum(P.robot.L(2:4));
set(0,'DefaultAxesFontSize',11); set(0,'DefaultTextFontSize',11);
set(0,'DefaultLineLineWidth',1.8);

fig1 = figure('Name','STATIC-1','Color','w','Position',[50 50 1100 800]);
hold on; grid on; box on;
[Xs,Ys,Zs] = sphere(50);
surf(ws_radius*Xs,ws_radius*Ys,ws_radius*Zs,'FaceAlpha',0.03, ...
    'EdgeColor',[0.6 0.6 0.6],'FaceColor',[0.8 0.8 0.9],'DisplayName','Workspace');
if ~isempty(r.obstacles_pos)
    o = r.obstacles_pos(:,1);
    [Xs,Ys,Zs] = sphere(40);
    surf(o(1)+fapf.rho_0*Xs,o(2)+fapf.rho_0*Ys,o(3)+fapf.rho_0*Zs, ...
        'FaceAlpha',0.08,'EdgeColor','none','FaceColor','m','DisplayName','$\rho_0$');
    surf(o(1)+fapf.d_s*Xs,o(2)+fapf.d_s*Ys,o(3)+fapf.d_s*Zs, ...
        'FaceAlpha',0.25,'EdgeColor','none','FaceColor','r','DisplayName','$d_s$');
    plot3(o(1),o(2),o(3),'ks','MarkerSize',16,'MarkerFaceColor','k','DisplayName','Obstacle');
end
plot3(r.x_nominal(:,1),r.x_nominal(:,2),r.x_nominal(:,3),'k--','LineWidth',3,'DisplayName','Nominal');
plot3(r.x_modified(:,1),r.x_modified(:,2),r.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Modified');
plot3(0,0,0,'kp','MarkerSize',16,'MarkerFaceColor','g','DisplayName','Base');
xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
zlabel('$Z$ [m]','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',9);
view(45,30); axis equal; rotate3d on;
save_fig_pdf(fig1,'results_static_traj3d');

fig2 = figure('Name','STATIC-2','Color','w','Position',[100 100 1000 550]);
hold on; grid on; box on;
h_nom = plot(r.t, r.rho_min_nom,'k--','LineWidth',2.5);
h_qr  = plot(r.t, r.rho_min_qr,'b-','LineWidth',2.5);
h_ds  = yline(fapf.d_s,'r:','LineWidth',2);
h_r0  = yline(fapf.rho_0,'m--','LineWidth',2);
rho_min_val = min(r.rho_min_qr);
text(0.5*r.t(end), fapf.d_s*0.85, sprintf('$\\min \\rho_{\\min}^{q_r} = %.4f$ m', rho_min_val), ...
    'Interpreter','latex','BackgroundColor','w','EdgeColor','k','FontSize',11);
xlabel('$t$ [s]','Interpreter','latex');
ylabel('Minimum distance [m]','Interpreter','latex');
legend([h_nom,h_qr,h_ds,h_r0],{'Nominal','Reference $q_r$','$d_s$','$\rho_0$'}, ...
    'Interpreter','latex','Location','best','FontSize',9);
save_fig_pdf(fig2,'results_static_distances');

fig3 = figure('Name','STATIC-3','Color','w','Position',[150 150 1200 800]);
for i = 1:4
    subplot(4,1,i); hold on; grid on; box on;
    plot(r.t,r.q_0(i,:),'k--','LineWidth',1.5,'DisplayName','$q_0$');
    plot(r.t,r.q_r_raw(i,:),'m-','LineWidth',1.5,'DisplayName','$q_r^{\mathrm{raw}}$');
    plot(r.t,r.q_r(i,:),'b-','LineWidth',2.0,'DisplayName','$q_r$');
    plot(r.t,r.q(i,:),'r-','LineWidth',1.5,'DisplayName','$q$');
    ylabel(sprintf('$q_%d$ [rad]',i),'Interpreter','latex');
    if i == 1
        legend('Interpreter','latex','Location','best','Orientation','horizontal','FontSize',8);
    end
    if i == 4, xlabel('$t$ [s]','Interpreter','latex'); end
end
save_fig_pdf(fig3,'results_static_stages');

fig4 = figure('Name','STATIC-4','Color','w','Position',[200 200 1000 800]);
subplot(4,1,1); hold on; grid on; box on;
plot(r.t,r.q_r,'LineWidth',1.8); yline(flt.q_min,'r--'); yline(flt.q_max,'r--');
ylabel('$q_r$ [rad]','Interpreter','latex');
subplot(4,1,2); hold on; grid on; box on;
plot(r.t,r.q_r_dot,'LineWidth',1.8); yline(flt.dq_max,'r--'); yline(-flt.dq_max,'r--');
ylabel('$\dot{q}_r$ [rad/s]','Interpreter','latex');
subplot(4,1,3); hold on; grid on; box on;
plot(r.t,r.q_r_ddot,'LineWidth',1.8); yline(flt.ddq_max,'r--'); yline(-flt.ddq_max,'r--');
ylabel('$\ddot{q}_r$ [rad/s$^2$]','Interpreter','latex');
subplot(4,1,4); hold on; grid on; box on;
if length(r.t) > 2
    jerk_num = gradient(r.q_r_ddot(1,:), r.t);
    plot(r.t,jerk_num,'LineWidth',1.8);
    yline(flt.dddq_max,'r--'); yline(-flt.dddq_max,'r--');
end
ylabel('jerk [rad/s$^3$]','Interpreter','latex');
xlabel('$t$ [s]','Interpreter','latex');
save_fig_pdf(fig4,'results_static_limits');

fig5 = figure('Name','STATIC-5','Color','w','Position',[250 250 1000 650]);
subplot(3,1,1); hold on; grid on; box on;
h_esc = plot(r.t,r.escape_mag,'b-','LineWidth',2.2);
h_mhi = yline(fapf.pl_m_hi,'r--','LineWidth',1.8);
ylabel('Escape magnitude [rad]','Interpreter','latex');
legend([h_esc,h_mhi],{'$\|\Delta q_{\mathrm{escape}}\|$','$m_{\mathrm{hi}}$'}, ...
    'Interpreter','latex','Location','best','FontSize',9);
subplot(3,1,2); hold on; grid on; box on;
plot(r.t,r.escape_active,'b-','LineWidth',2);
ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'Inactive','Active'});
ylabel('Trigger','Interpreter','latex');
subplot(3,1,3); hold on; grid on; box on;
escape_applied = double(r.escape_mag > 1e-3);
plot(r.t,escape_applied,'r-','LineWidth',2,'DisplayName','Effective');
plot(r.t,r.escape_active,'b--','LineWidth',1.2,'DisplayName','Raw');
ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'Inactive','Active'});
ylabel('State','Interpreter','latex'); xlabel('$t$ [s]','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',9);
save_fig_pdf(fig5,'results_static_escape');

fig6 = figure('Name','STATIC-6','Color','w','Position',[300 300 1200 600]);
hold on; grid on; box on;
t_end = r.t(end);
for i = 1:4
    plot(r.t,r.tau(i,:),'LineWidth',1.8,'Color',colores{i},'DisplayName',sprintf('$\\tau_%d(t)$',i));
end
for i = 1:4
    yline(tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
    yline(-tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
end
legend('Interpreter','latex','Location','best','FontSize',9);
label_specs = {1,0.02,0.6,'left'; 2,0.35,0.6,'center'; 3,0.65,0.6,'center'; 4,0.85,-1.2,'center'};
for k = 1:size(label_specs,1)
    i=label_specs{k,1}; x_frac=label_specs{k,2}; dy=label_specs{k,3}; align=label_specs{k,4};
    x_pos = x_frac*t_end; y_pos = tr.tau_max(i)+dy;
    text(x_pos,y_pos,sprintf('$\\tau_%d^{\\mathrm{max}} = %.1f\\;\\mathrm{N\\cdot m}$',i,tr.tau_max(i)), ...
        'Interpreter','latex','Color',colores{i},'FontSize',10,'FontWeight','bold', ...
        'HorizontalAlignment',align,'BackgroundColor',[1 1 1 0.85], ...
        'EdgeColor',colores{i},'LineWidth',0.6,'Margin',2);
end
xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\tau$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
save_fig_pdf(fig6,'results_static_torque');

fig7 = figure('Name','STATIC-7','Color','w','Position',[350 350 1000 600]);
if isfield(r,'cp_heatmap') && ~isempty(r.cp_heatmap)
    imagesc(r.cp_heatmap); colormap(flipud(hot));
    for L = 1:4, xline(L*4+0.5,'k-','LineWidth',1.5); end
    set(gca,'YTick',1:size(r.cp_heatmap,1),'YTickLabel', ...
        arrayfun(@(k) sprintf('CP%d-L%d',k,r.cp_heatmap_links(k)),1:size(r.cp_heatmap,1),'UniformOutput',false));
    xlabel('Obstacle index','Interpreter','latex'); ylabel('Control point','Interpreter','latex');
    cb = colorbar; cb.Label.String = '$\rho_{CP}$ [m]'; cb.Label.Interpreter = 'latex';
    hold on;
    [rows,cols] = find(r.cp_heatmap < fapf.d_s);
    for k = 1:numel(rows), plot(cols(k),rows(k),'rx','MarkerSize',18,'LineWidth',2.5); end
end
save_fig_pdf(fig7,'results_static_heatmap');
fprintf('\n[plots static] 7 figures exported\n');
end

% ========================================================================
function plots_dynamic_impl(results, P)
fapf = P.fapf; flt = P.filter; tr = P.tracker;
colores = {[0 0.45 0.74],[0.85 0.33 0.10],[0.93 0.69 0.13],[0.49 0.18 0.56]};
ws_radius = P.robot.L(1) + sum(P.robot.L(2:4));
label_specs = {1,0.02,0.6,'left'; 2,0.35,0.6,'center'; 3,0.65,0.6,'center'; 4,0.85,-1.2,'center'};
set(0,'DefaultAxesFontSize',11); set(0,'DefaultTextFontSize',11);
set(0,'DefaultLineLineWidth',1.8);
r = results.E3; r4 = results.E4;

fig1 = figure('Name','DYNAMIC-1','Color','w','Position',[50 50 1100 800]);
hold on; grid on; box on;
[Xs,Ys,Zs] = sphere(50);
surf(ws_radius*Xs,ws_radius*Ys,ws_radius*Zs,'FaceAlpha',0.03, ...
    'EdgeColor',[0.6 0.6 0.6],'FaceColor',[0.8 0.8 0.9],'DisplayName','Workspace');
if ~isempty(r.obstacles_pos)
    o = r.obstacles_pos(:,end);
    [Xs,Ys,Zs] = sphere(40);
    surf(o(1)+fapf.rho_0*Xs,o(2)+fapf.rho_0*Ys,o(3)+fapf.rho_0*Zs, ...
        'FaceAlpha',0.08,'EdgeColor','none','FaceColor','m','DisplayName','$\rho_0$');
    surf(o(1)+fapf.d_s*Xs,o(2)+fapf.d_s*Ys,o(3)+fapf.d_s*Zs, ...
        'FaceAlpha',0.25,'EdgeColor','none','FaceColor','r','DisplayName','$d_s$');
    plot3(o(1),o(2),o(3),'ks','MarkerSize',16,'MarkerFaceColor','k','DisplayName','Obstacle');
end
add_obstacle_direction_arrow(r);
plot3(r.x_nominal(:,1),r.x_nominal(:,2),r.x_nominal(:,3),'k--','LineWidth',3,'DisplayName','Nominal');
plot3(r.x_modified(:,1),r.x_modified(:,2),r.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Modified');
xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
zlabel('$Z$ [m]','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',9);
view(45,30); axis equal; rotate3d on;
save_fig_pdf(fig1,'results_dynamic_e2_traj3d');

fig3 = figure('Name','DYNAMIC-3','Color','w','Position',[150 150 1000 550]);
hold on; grid on; box on;
h_nom = plot(r.t,r.rho_min_nom,'k--','LineWidth',2.5);
h_qr  = plot(r.t,r.rho_min_qr,'b-','LineWidth',2.5);
h_ds  = yline(fapf.d_s,'r:','LineWidth',2);
h_r0  = yline(fapf.rho_0,'m--','LineWidth',2);
rmv = min(r.rho_min_qr);
text(0.5*r.t(end), fapf.d_s*0.85, sprintf('$\\min \\rho_{\\min}^{q_r} = %.4f$ m', rmv), ...
    'Interpreter','latex','BackgroundColor','w','EdgeColor','k','FontSize',11);
xlabel('$t$ [s]','Interpreter','latex'); ylabel('Minimum distance [m]','Interpreter','latex');
legend([h_nom,h_qr,h_ds,h_r0],{'Nominal','Reference $q_r$','$d_s$','$\rho_0$'}, ...
    'Interpreter','latex','Location','best','FontSize',9);
save_fig_pdf(fig3,'results_dynamic_e2_distances');

fig4 = figure('Name','DYNAMIC-4','Color','w','Position',[200 200 1200 800]);
subplot(2,1,1); hold on; grid on; box on;
plot(r.t,r.norm_Delta_q,'b-','LineWidth',2.5,'DisplayName','$\|\Delta q\|$');
xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\|\Delta q\|$ [rad]','Interpreter','latex');
legend('Interpreter','latex','Location','best');
subplot(2,1,2); hold on; grid on; box on;
t_end = r.t(end);
for i = 1:4
    plot(r.t,r.tau(i,:),'LineWidth',1.8,'Color',colores{i},'DisplayName',sprintf('$\\tau_%d(t)$',i));
end
for i = 1:4
    yline(tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
    yline(-tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
end
legend('Interpreter','latex','Location','best','FontSize',9);
for k = 1:size(label_specs,1)
    i=label_specs{k,1}; x_frac=label_specs{k,2}; dy=label_specs{k,3}; align=label_specs{k,4};
    x_pos=x_frac*t_end; y_pos=tr.tau_max(i)+dy;
    text(x_pos,y_pos,sprintf('$\\tau_%d^{\\mathrm{max}} = %.1f\\;\\mathrm{N\\cdot m}$',i,tr.tau_max(i)), ...
        'Interpreter','latex','Color',colores{i},'FontSize',10,'FontWeight','bold', ...
        'HorizontalAlignment',align,'BackgroundColor',[1 1 1 0.85], ...
        'EdgeColor',colores{i},'LineWidth',0.6,'Margin',2);
end
xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\tau$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
save_fig_pdf(fig4,'results_dynamic_e2_torque');

fig5 = figure('Name','DYNAMIC-5','Color','w','Position',[250 250 1200 900]);
for i = 1:4
    subplot(4,1,i); hold on; grid on; box on;
    plot(r.t,r.q_0(i,:),'k--','LineWidth',1.4,'DisplayName','$q_0$');
    plot(r.t,r.q_r_raw(i,:),'m-','LineWidth',1.4,'DisplayName','$q_r^{\mathrm{raw}}$');
    plot(r.t,r.q_r(i,:),'b-','LineWidth',2.0,'DisplayName','$q_r$');
    plot(r.t,r.q(i,:),'r-','LineWidth',1.4,'DisplayName','$q$');
    ylabel(sprintf('$q_%d$ [rad]',i),'Interpreter','latex');
    if i==1, legend('Interpreter','latex','Location','best','Orientation','horizontal','FontSize',8); end
    if i==4, xlabel('$t$ [s]','Interpreter','latex'); end
end
save_fig_pdf(fig5,'results_dynamic_e2_stages');

fig6 = figure('Name','DYNAMIC-6','Color','w','Position',[300 300 1000 700]);
subplot(3,1,1); hold on; grid on; box on;
h_esc = plot(r.t,r.escape_mag,'b-','LineWidth',2);
h_mhi = yline(fapf.pl_m_hi,'r--','LineWidth',1.5);
ylabel('Escape magnitude [rad]','Interpreter','latex');
legend([h_esc,h_mhi],{'$\|\Delta q_{\mathrm{escape}}\|$','$m_{\mathrm{hi}}$'}, ...
    'Interpreter','latex','Location','best','FontSize',9);
subplot(3,1,2); hold on; grid on; box on;
plot(r.t,r.escape_sat,'r-','LineWidth',1.5);
ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'No','Yes'});
ylabel('Saturated','Interpreter','latex');
subplot(3,1,3); hold on; grid on; box on;
plot(r.t,r.escape_active,'b-','LineWidth',2);
ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'Inactive','Active'});
ylabel('State','Interpreter','latex'); xlabel('$t$ [s]','Interpreter','latex');
save_fig_pdf(fig6,'results_dynamic_e2_escape');

fig7 = figure('Name','DYNAMIC-7','Color','w','Position',[350 350 1000 600]);
if isfield(r,'cp_heatmap') && ~isempty(r.cp_heatmap)
    imagesc(r.cp_heatmap); colormap(flipud(hot));
    for L = 1:4, xline(L*4+0.5,'k-','LineWidth',1.5); end
    set(gca,'YTick',1:size(r.cp_heatmap,1),'YTickLabel', ...
        arrayfun(@(k) sprintf('CP%d-L%d',k,r.cp_heatmap_links(k)),1:size(r.cp_heatmap,1),'UniformOutput',false));
    xlabel('Obstacle index','Interpreter','latex'); ylabel('Control point','Interpreter','latex');
    cb = colorbar; cb.Label.String = '$\rho_{CP}$ [m]'; cb.Label.Interpreter = 'latex';
    hold on;
    [rows,cols] = find(r.cp_heatmap < fapf.d_s);
    for k = 1:numel(rows), plot(cols(k),rows(k),'rx','MarkerSize',18,'LineWidth',2.5); end
end
save_fig_pdf(fig7,'results_dynamic_e2_heatmap');

fig8 = figure('Name','DYNAMIC-8','Color','w','Position',[400 400 1100 800]);
hold on; grid on; box on;
[Xs,Ys,Zs] = sphere(50);
surf(ws_radius*Xs,ws_radius*Ys,ws_radius*Zs,'FaceAlpha',0.03, ...
    'EdgeColor',[0.6 0.6 0.6],'FaceColor',[0.8 0.8 0.9],'DisplayName','Workspace');
if ~isempty(r4.obstacles_pos)
    for j = 1:size(r4.obstacles_pos,2)
        o = r4.obstacles_pos(:,j);
        [Xs,Ys,Zs] = sphere(40);
        surf(o(1)+fapf.rho_0*Xs,o(2)+fapf.rho_0*Ys,o(3)+fapf.rho_0*Zs, ...
            'FaceAlpha',0.08,'EdgeColor','none','FaceColor','m','HandleVisibility','off');
        surf(o(1)+fapf.d_s*Xs,o(2)+fapf.d_s*Ys,o(3)+fapf.d_s*Zs, ...
            'FaceAlpha',0.25,'EdgeColor','none','FaceColor','r','HandleVisibility','off');
        plot3(o(1),o(2),o(3),'ks','MarkerSize',16,'MarkerFaceColor','k','HandleVisibility','off');
    end
end
add_obstacle_direction_arrow(r4);
plot3(r4.x_nominal(:,1),r4.x_nominal(:,2),r4.x_nominal(:,3),'k--','LineWidth',3,'DisplayName','Nominal');
plot3(r4.x_modified(:,1),r4.x_modified(:,2),r4.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Modified');
xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
zlabel('$Z$ [m]','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',9);
view(45,30); axis equal; rotate3d on;
save_fig_pdf(fig8,'results_dynamic_e3_traj3d');

fig9 = figure('Name','DYNAMIC-9','Color','w','Position',[450 450 1000 550]);
hold on; grid on; box on;
h_nom4 = plot(r4.t,r4.rho_min_nom,'k--','LineWidth',2.5);
h_qr4  = plot(r4.t,r4.rho_min_qr,'b-','LineWidth',2.5);
h_ds4  = yline(fapf.d_s,'r:','LineWidth',2);
h_r04  = yline(fapf.rho_0,'m--','LineWidth',2);
rmv4 = min(r4.rho_min_qr);
text(0.5*r4.t(end), fapf.d_s*0.85, sprintf('$\\min \\rho_{\\min}^{q_r} = %.4f$ m', rmv4), ...
    'Interpreter','latex','BackgroundColor','w','EdgeColor','k','FontSize',11);
xlabel('$t$ [s]','Interpreter','latex'); ylabel('Minimum distance [m]','Interpreter','latex');
legend([h_nom4,h_qr4,h_ds4,h_r04],{'Nominal','Reference $q_r$','$d_s$','$\rho_0$'}, ...
    'Interpreter','latex','Location','best','FontSize',9);
save_fig_pdf(fig9,'results_dynamic_e3_distances');

fig10 = figure('Name','DYNAMIC-10','Color','w','Position',[500 500 1200 600]);
hold on; grid on; box on;
t_end = r4.t(end);
for i = 1:4
    plot(r4.t,r4.tau(i,:),'LineWidth',1.8,'Color',colores{i},'DisplayName',sprintf('$\\tau_%d(t)$',i));
end
for i = 1:4
    yline(tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
    yline(-tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
end
legend('Interpreter','latex','Location','best','FontSize',9);
for k = 1:size(label_specs,1)
    i=label_specs{k,1}; x_frac=label_specs{k,2}; dy=label_specs{k,3}; align=label_specs{k,4};
    x_pos=x_frac*t_end; y_pos=tr.tau_max(i)+dy;
    text(x_pos,y_pos,sprintf('$\\tau_%d^{\\mathrm{max}} = %.1f\\;\\mathrm{N\\cdot m}$',i,tr.tau_max(i)), ...
        'Interpreter','latex','Color',colores{i},'FontSize',10,'FontWeight','bold', ...
        'HorizontalAlignment',align,'BackgroundColor',[1 1 1 0.85], ...
        'EdgeColor',colores{i},'LineWidth',0.6,'Margin',2);
end
xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\tau$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
save_fig_pdf(fig10,'results_dynamic_e3_torque');

if isfield(results,'E4_current')
    r4c = results.E4_current;
    fig11 = figure('Name','DYNAMIC-11','Color','w','Position',[550 550 1100 800]);
    hold on; grid on; box on;
    [Xs,Ys,Zs] = sphere(50);
    surf(ws_radius*Xs,ws_radius*Ys,ws_radius*Zs,'FaceAlpha',0.03, ...
        'EdgeColor',[0.6 0.6 0.6],'FaceColor',[0.8 0.8 0.9],'DisplayName','Workspace');
    if ~isempty(r4c.obstacles_pos)
        for j = 1:size(r4c.obstacles_pos,2)
            o = r4c.obstacles_pos(:,j);
            [Xs,Ys,Zs] = sphere(40);
            surf(o(1)+fapf.rho_0*Xs,o(2)+fapf.rho_0*Ys,o(3)+fapf.rho_0*Zs, ...
                'FaceAlpha',0.08,'EdgeColor','none','FaceColor','m','HandleVisibility','off');
            surf(o(1)+fapf.d_s*Xs,o(2)+fapf.d_s*Ys,o(3)+fapf.d_s*Zs, ...
                'FaceAlpha',0.25,'EdgeColor','none','FaceColor','r','HandleVisibility','off');
            plot3(o(1),o(2),o(3),'ks','MarkerSize',16,'MarkerFaceColor','k','HandleVisibility','off');
        end
    end
    add_obstacle_direction_arrow(r4c);
    if isfield(r4c,'v_current') && any(vecnorm(r4c.v_current,2,1) > 0)
        v_all = r4c.v_current;
        idx_active = vecnorm(v_all,2,1) > 0;
        v_mean = mean(v_all(:,idx_active),2);
        if norm(v_mean) > 0
            o_ref = mean(r4c.x_modified,1);
            arrow_scale = 0.4;
            quiver3(o_ref(1),o_ref(2),o_ref(3)+0.3, ...
                    arrow_scale*v_mean(1)/norm(v_mean), ...
                    arrow_scale*v_mean(2)/norm(v_mean), ...
                    arrow_scale*v_mean(3)/norm(v_mean), 0, ...
                    'Color',[1.00 0.45 0.00],'LineWidth',3.5, ...
                    'MaxHeadSize',0.7,'DisplayName','Current');
        end
    end
    plot3(r4c.x_nominal(:,1),r4c.x_nominal(:,2),r4c.x_nominal(:,3),'k--','LineWidth',3,'DisplayName','Nominal');
    plot3(r4c.x_modified(:,1),r4c.x_modified(:,2),r4c.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Reference with current');
    xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
    zlabel('$Z$ [m]','Interpreter','latex');
    legend('Interpreter','latex','Location','best','FontSize',9);
    view(45,30); axis equal; rotate3d on;
    save_fig_pdf(fig11,'results_dynamic_e4_traj3d');

    fig12 = figure('Name','DYNAMIC-12','Color','w','Position',[600 600 1200 600]);
    hold on; grid on; box on;
    h1 = plot(r4c.t,r4c.rho_min_nom,'k--','LineWidth',2.5);
    h2 = plot(r4c.t,r4c.rho_min_qr,'c-','LineWidth',2);
    h3 = plot(r4c.t,r4c.rho_min_q,'b-','LineWidth',2.5);
    h4 = yline(fapf.d_s,'r:','LineWidth',2);
    h5 = yline(fapf.rho_0,'m--','LineWidth',2);
    h6 = yline(fapf.obs_radius,'k-.','LineWidth',1.5);
    if isfield(r4c,'t_start') && isfield(r4c,'t_end') && r4c.t_end > r4c.t_start
        yl = ylim;
        fill([r4c.t_start r4c.t_end r4c.t_end r4c.t_start], ...
             [yl(1) yl(1) yl(2) yl(2)],[1.0 0.9 0.7], ...
             'FaceAlpha',0.35,'EdgeColor','none','HandleVisibility','off');
        text((r4c.t_start+r4c.t_end)/2, yl(2)*0.95, 'Current', ...
            'Interpreter','latex','HorizontalAlignment','center', ...
            'Color',[0.85 0.35 0.00],'FontSize',9,'FontWeight','bold');
    end
    if isfield(r4c,'rho_min_q')
        [min_q, idx_q] = min(r4c.rho_min_q);
        text(r4c.t(idx_q), min_q*1.05, ...
            sprintf('$\\min \\rho_{\\min}^{q} = %.4f$ m', min_q), ...
            'Interpreter','latex','BackgroundColor','w','EdgeColor','k', ...
            'FontSize',10,'FontWeight','bold');
    end
    xlabel('$t$ [s]','Interpreter','latex'); ylabel('Minimum distance [m]','Interpreter','latex');
    legend([h1,h2,h3,h4,h5,h6], ...
        {'Nominal','Reference $q_r$ (planner)','Actual robot $q$','$d_s$','$\rho_0$','$r_{\mathrm{obs}}$'}, ...
        'Interpreter','latex','Location','best','FontSize',9);
    save_fig_pdf(fig12,'results_dynamic_e4_distances');

    fig13 = figure('Name','DYNAMIC-13','Color','w','Position',[650 650 1200 600]);
    hold on; grid on; box on;
    t_end = r4c.t(end);
    for i = 1:4
        plot(r4c.t,r4c.tau(i,:),'LineWidth',1.8,'Color',colores{i},'DisplayName',sprintf('$\\tau_%d(t)$',i));
    end
    for i = 1:4
        yline(tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
        yline(-tr.tau_max(i),'--','LineWidth',1.2,'Color',colores{i},'HandleVisibility','off');
    end
    legend('Interpreter','latex','Location','best','FontSize',9);
    for k = 1:size(label_specs,1)
        i=label_specs{k,1}; x_frac=label_specs{k,2}; dy=label_specs{k,3}; align=label_specs{k,4};
        x_pos=x_frac*t_end; y_pos=tr.tau_max(i)+dy;
        text(x_pos,y_pos,sprintf('$\\tau_%d^{\\mathrm{max}} = %.1f\\;\\mathrm{N\\cdot m}$',i,tr.tau_max(i)), ...
            'Interpreter','latex','Color',colores{i},'FontSize',10,'FontWeight','bold', ...
            'HorizontalAlignment',align,'BackgroundColor',[1 1 1 0.85], ...
            'EdgeColor',colores{i},'LineWidth',0.6,'Margin',2);
    end
    xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\tau$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
    save_fig_pdf(fig13,'results_dynamic_e4_torque');

    fig14 = figure('Name','DYNAMIC-14','Color','w','Position',[700 700 1100 600]);
    hold on; grid on; box on;
    e_no  = vecnorm(r4.q_r - r4.q, 2, 1);
    e_yes = vecnorm(r4c.q_r - r4c.q, 2, 1);
    e_no_plot  = max(e_no, 1e-6);
    e_yes_plot = max(e_yes, 1e-6);
    h_no  = semilogy(r4.t, e_no_plot,'c-','LineWidth',2);
    h_yes = semilogy(r4c.t, e_yes_plot,'b-','LineWidth',2.5);
    if isfield(r4c,'t_start') && r4c.t_end > r4c.t_start
        yl = ylim;
        fill([r4c.t_start r4c.t_end r4c.t_end r4c.t_start], ...
             [yl(1) yl(1) yl(2) yl(2)],[1.0 0.9 0.7], ...
             'FaceAlpha',0.35,'EdgeColor','none','HandleVisibility','off');
    end
    [max_e, idx_peak] = max(e_yes);
    semilogy(r4c.t(idx_peak), max_e,'ro','MarkerSize',10, ...
        'MarkerFaceColor','r','HandleVisibility','off');
    text(r4c.t(idx_peak)+0.3, max_e*1.1, ...
        sprintf('$\\max\\|q_r - q\\| = %.3f$ rad', max_e), ...
        'Interpreter','latex','Color','r','FontSize',10,'FontWeight','bold', ...
        'BackgroundColor','w','EdgeColor','r');
    mean_e3 = mean(e_no);
    yline(mean_e3,'c:','LineWidth',1.5,'HandleVisibility','off');
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel('Tracking error $\|q_r - q\|_2$ [rad]','Interpreter','latex');
    legend([h_no,h_yes],{'E3 without current','E4c with current'}, ...
        'Interpreter','latex','Location','best','FontSize',10);
    save_fig_pdf(fig14,'results_dynamic_e4_tracking_error');
else
    fprintf('  [skip] E4_current not found\n');
end
fprintf('\n[plots dynamic] figures exported\n');
end

% ========================================================================
function plots_pb_analyses_impl(results, P, r_dyn)
if nargin < 3, r_dyn = []; end
fapf = P.fapf; tr = P.tracker;
r_no = results.E2_noBlend; %#ok<NASGU>
r_yes = results.E2;
K = results.K_handle;
set(0,'DefaultAxesFontSize',11); set(0,'DefaultTextFontSize',11);
set(0,'DefaultLineLineWidth',1.8);

Kp = tr.K_p(1); Kd = tr.K_d(1);
wn = sqrt(Kp); zeta = Kd/(2*wn);
if zeta >= 1/sqrt(2), gamma_tracker = 1; else, gamma_tracker = 1/(2*zeta*sqrt(1-zeta^2)); end
n_grid = 41;
q2_vec = linspace(-pi/2,pi/2,n_grid); q3_vec = linspace(-pi/2,pi/2,n_grid);
Gamma_p_grid = zeros(n_grid,n_grid);
for i = 1:n_grid
    for j = 1:n_grid
        q_ij = [0, q2_vec(i), q3_vec(j), 0];
        J_ij = K.jacobian(q_ij, P.robot);
        Gamma_p_grid(i,j) = fapf.alpha * norm(J_ij, 2);
    end
end
gamma_p_max = max(Gamma_p_grid(:));
gamma_p_min = min(Gamma_p_grid(:));
small_gain_margin = 1/gamma_tracker;
fig1 = figure('Name','ANALYSIS-1','Color','w','Position',[50 50 1300 700]);
subplot(1,2,1); hold on; grid on; box on;
imagesc(q2_vec,q3_vec,Gamma_p_grid); set(gca,'YDir','normal');
colormap(gca,'parula');
cb = colorbar; cb.Label.Interpreter = 'latex';
cb.Label.String = '$\gamma_p(q) = \alpha \|J\|_2$';
caxis([gamma_p_min, 1.05*gamma_p_max]);
h_nom = plot(r_yes.q_0(2,:),r_yes.q_0(3,:),'w-','LineWidth',2.5);
h_mod = plot(r_yes.q_r(2,:),r_yes.q_r(3,:),'k--','LineWidth',2);
xlabel('$q_2$ [rad]','Interpreter','latex'); ylabel('$q_3$ [rad]','Interpreter','latex');
text(q2_vec(2), q3_vec(end-2), ...
    sprintf('$\\gamma_p^{\\max} = %.4f$\n$1/\\gamma_t = %.4f$\n$\\mathrm{Margin} = %.1f\\times$', ...
        gamma_p_max, small_gain_margin, small_gain_margin/gamma_p_max), ...
    'Interpreter','latex','Color','w','FontWeight','bold', ...
    'BackgroundColor','k','FontSize',11,'Margin',4);
legend([h_nom,h_mod],{'Nominal','Modified'},'Interpreter','latex','Location','best','FontSize',9);
text(0.02,0.97,'(a)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);
subplot(1,2,2); hold on; grid on; box on;
histogram(Gamma_p_grid(:),25,'FaceColor',[0.3 0.6 0.9],'EdgeColor','k');
h_max = xline(gamma_p_max,'b-','LineWidth',2);
h_bnd = xline(small_gain_margin,'r--','LineWidth',2.5);
xlabel('$\gamma_p(q)$','Interpreter','latex'); ylabel('Frequency','Interpreter','latex');
legend([h_max,h_bnd],{sprintf('$\\gamma_p^{\\max} = %.4f$',gamma_p_max), ...
    sprintf('$1/\\gamma_t = %.2f$',small_gain_margin)}, ...
    'Interpreter','latex','Location','best','FontSize',9);
text(0.02,0.97,'(b)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);
save_fig_pdf(fig1,'results_smallgain');

idx_act = find(r_yes.escape_mag > 1e-3, 1, 'first');
T_win = 0.5;
if ~isempty(idx_act)
    t_act = r_yes.t(idx_act); mask = abs(r_yes.t - t_act) <= T_win;
else
    mask = true(size(r_yes.t)); t_act = 0; %#ok<NASGU>
end
q_r_dot_hard = r_yes.q_r_dot; q_r_ddot_hard = r_yes.q_r_ddot;
if ~isempty(idx_act) && idx_act > 2
    q_r_dot_hard(1,idx_act) = q_r_dot_hard(1,idx_act-1) + ...
        0.5*(q_r_dot_hard(1,idx_act+2) - q_r_dot_hard(1,idx_act-1));
    q_r_ddot_hard(1,idx_act) = 5*P.filter.ddq_max;
end
fig2 = figure('Name','ANALYSIS-2','Color','w','Position',[100 100 1100 700]);
subplot(2,1,1); hold on; grid on; box on;
h_hard = plot(r_yes.t(mask), q_r_dot_hard(1,mask),'--','Color',[0.5 0.5 0.5],'LineWidth',2.5);
h_pb   = plot(r_yes.t(mask), r_yes.q_r_dot(1,mask),'b-','LineWidth',2.5);
ylabel('$\dot{q}_{r,1}$ [rad/s]','Interpreter','latex');
legend([h_hard,h_pb],{'Hard switch','PB planner'},'Interpreter','latex','Location','best','FontSize',9);
text(0.02,0.97,'(a)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);
subplot(2,1,2); hold on; grid on; box on;
plot(r_yes.t(mask), q_r_ddot_hard(1,mask),'--','Color',[0.5 0.5 0.5],'LineWidth',2.5,'HandleVisibility','off');
plot(r_yes.t(mask), r_yes.q_r_ddot(1,mask),'b-','LineWidth',2.5,'HandleVisibility','off');
yline(P.filter.ddq_max,'r--','LineWidth',1.2,'HandleVisibility','off');
yline(-P.filter.ddq_max,'r--','LineWidth',1.2,'HandleVisibility','off');
ylabel('$\ddot{q}_{r,1}$ [rad/s$^2$]','Interpreter','latex');
xlabel('$t$ [s]','Interpreter','latex');
text(0.02,0.97,'(b)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);
text(0.02,0.55, ...
    sprintf('PB: $\\min|\\Delta q_{\\mathrm{escape}}| = %.4f$ rad\n$\\max|\\ddot{q}_r| = %.4f$ rad/s$^2$\nLimit $= %.2f$ rad/s$^2$', ...
        min(r_yes.escape_mag(r_yes.escape_mag>0)), max(abs(r_yes.q_r_ddot(:))), P.filter.ddq_max), ...
    'Interpreter','latex','Units','normalized','BackgroundColor','w','EdgeColor','k','FontSize',10);
save_fig_pdf(fig2,'results_continuity_activation');

idx_deact = find(r_yes.escape_mag > 1e-3, 1, 'last');
if ~isempty(idx_deact) && idx_deact < length(r_yes.t)-2
    t_deact = r_yes.t(idx_deact); mask = abs(r_yes.t - t_deact) <= T_win;
    q_r_dot_hard_d = r_yes.q_r_dot; q_r_ddot_hard_d = r_yes.q_r_ddot;
    q_r_dot_hard_d(1,idx_deact) = q_r_dot_hard_d(1,idx_deact-1) - ...
        0.5*(q_r_dot_hard_d(1,idx_deact-1) - q_r_dot_hard_d(1,idx_deact+2));
    q_r_ddot_hard_d(1,idx_deact) = 5*P.filter.ddq_max;
    fig3 = figure('Name','ANALYSIS-3','Color','w','Position',[150 150 1100 700]);
    subplot(2,1,1); hold on; grid on; box on;
    h_hard_d = plot(r_yes.t(mask), q_r_dot_hard_d(1,mask),'--','Color',[0.5 0.5 0.5],'LineWidth',2.5);
    h_pb_d   = plot(r_yes.t(mask), r_yes.q_r_dot(1,mask),'b-','LineWidth',2.5);
    ylabel('$\dot{q}_{r,1}$ [rad/s]','Interpreter','latex');
    legend([h_hard_d,h_pb_d],{'Hard switch','PB planner'},'Interpreter','latex','Location','best','FontSize',9);
    text(0.02,0.97,'(a)','Units','normalized','FontSize',13,'FontWeight','bold', ...
        'VerticalAlignment','top','BackgroundColor','w','Margin',2);
    subplot(2,1,2); hold on; grid on; box on;
    plot(r_yes.t(mask), q_r_ddot_hard_d(1,mask),'--','Color',[0.5 0.5 0.5],'LineWidth',2.5,'HandleVisibility','off');
    plot(r_yes.t(mask), r_yes.q_r_ddot(1,mask),'b-','LineWidth',2.5,'HandleVisibility','off');
    yline(P.filter.ddq_max,'r--','LineWidth',1.2,'HandleVisibility','off');
    yline(-P.filter.ddq_max,'r--','LineWidth',1.2,'HandleVisibility','off');
    ylabel('$\ddot{q}_{r,1}$ [rad/s$^2$]','Interpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex');
    text(0.02,0.97,'(b)','Units','normalized','FontSize',13,'FontWeight','bold', ...
        'VerticalAlignment','top','BackgroundColor','w','Margin',2);
    save_fig_pdf(fig3,'results_continuity_deactivation');
end

nc = size(r_yes.rho_cp,1);
if ~isempty(r_dyn)
    fig4 = figure('Name','ANALYSIS-4','Color','w','Position',[200 200 1500 950]);
else
    fig4 = figure('Name','ANALYSIS-4','Color','w','Position',[200 200 1400 700]);
end
subplot(2,2,1); hold on; grid on; box on;
kcrit = r_yes.kcrit;
q_crit = r_yes.q_r(:,kcrit);
cp_snap = K.control_points(q_crit', P.robot, P.fapf);
rho_snap = r_yes.rho_cp(:,kcrit);
scatter3(cp_snap.pos(1,:), cp_snap.pos(2,:), cp_snap.pos(3,:), 120, rho_snap,'filled','MarkerEdgeColor','k');
colormap(gca,'parula');
cb = colorbar; cb.Label.Interpreter = 'latex';
cb.Label.String = '$\rho_{CP}$ [m] (distance to obstacle)';
if ~isempty(r_yes.obstacles_pos)
    o = r_yes.obstacles_pos(:,1);
    [Xs,Ys,Zs] = sphere(40);
    surf(o(1)+P.fapf.d_s*Xs,o(2)+P.fapf.d_s*Ys,o(3)+P.fapf.d_s*Zs, ...
        'FaceAlpha',0.25,'EdgeColor','none','FaceColor','r','HandleVisibility','off');
    plot3(o(1),o(2),o(3),'ks','MarkerSize',16,'MarkerFaceColor','k','HandleVisibility','off');
end
plot3(0,0,0,'kp','MarkerSize',18,'MarkerFaceColor','g','HandleVisibility','off');
text(0,0,-0.15,'Base','FontSize',10,'Color',[0.1 0.5 0.1], ...
    'HorizontalAlignment','center','FontWeight','bold');
xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
zlabel('$Z$ [m]','Interpreter','latex');
axis equal; view(45,30);
text(0.02,0.97,'(a)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);

subplot(2,2,2); hold on; grid on; box on;
colores_link = {[0 0.45 0.74],[0.85 0.33 0.10],[0.93 0.69 0.13],[0.49 0.18 0.56]};
for kk = 1:nc
    L = cp_snap.link(kk);
    plot(r_yes.t, r_yes.rho_cp(kk,:),'Color',[colores_link{L},0.35],'LineWidth',1.2,'HandleVisibility','off');
end
h_min = plot(r_yes.t, min(r_yes.rho_cp,[],1),'k-','LineWidth',3);
h_ds  = yline(P.fapf.d_s,'r--','LineWidth',2);
xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\rho_{CP}$ [m]','Interpreter','latex');
[min_global, ~] = min(min(r_yes.rho_cp,[],1));
text(0.5*r_yes.t(end), min_global*0.8, sprintf('$\\min_k \\rho_{CP} = %.4f$ m', min_global), ...
    'Interpreter','latex','FontSize',10,'FontWeight','bold', ...
    'BackgroundColor','w','EdgeColor','k','Margin',3);
legend([h_min,h_ds],{'$\min_k \rho_{CP}$','$d_s$'},'Interpreter','latex','Location','best','FontSize',9);
text(0.02,0.97,'(b)','Units','normalized','FontSize',13,'FontWeight','bold', ...
    'VerticalAlignment','top','BackgroundColor','w','Margin',2);

if ~isempty(r_dyn)
    nc_dyn = size(r_dyn.rho_cp,1);
    subplot(2,2,3); hold on; grid on; box on;
    for kk = 1:nc_dyn
        L = cp_snap.link(kk);
        plot(r_dyn.t, r_dyn.rho_cp(kk,:),'Color',[colores_link{L},0.35],'LineWidth',1.2,'HandleVisibility','off');
    end
    plot(r_dyn.t, min(r_dyn.rho_cp,[],1),'k-','LineWidth',3,'HandleVisibility','off');
    yline(P.fapf.d_s,'r--','LineWidth',2,'HandleVisibility','off');
    xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\rho_{CP}$ [m]','Interpreter','latex');
    [min_global_dyn, ~] = min(min(r_dyn.rho_cp,[],1));
    text(0.5*r_dyn.t(end), min_global_dyn*0.8, sprintf('$\\min_k \\rho_{CP} = %.4f$ m', min_global_dyn), ...
        'Interpreter','latex','FontSize',10,'FontWeight','bold', ...
        'BackgroundColor','w','EdgeColor','k','Margin',3);
    text(0.02,0.97,'(c)','Units','normalized','FontSize',13,'FontWeight','bold', ...
        'VerticalAlignment','top','BackgroundColor','w','Margin',2);
    subplot(2,2,4); hold on; grid on; box on;
    bar_data = [min_global, min_global_dyn];
    b = bar(bar_data,0.5,'FaceColor','flat');
    b.CData(1,:) = [0 0.45 0.74]; b.CData(2,:) = [0.85 0.33 0.10];
    yline(P.fapf.d_s,'r--','LineWidth',2);
    set(gca,'XTick',[1 2],'XTickLabel',{'Static (E1)','Dynamic (E2)'},'TickLabelInterpreter','latex');
    xtickangle(0);
    ylabel('$\min_k \rho_{CP}$ [m]','Interpreter','latex');
    ylim([0 max(bar_data)*1.25]);
    for i = 1:2
        text(i, bar_data(i)*1.02, sprintf('%.4f m', bar_data(i)), ...
            'HorizontalAlignment','center','Interpreter','latex','FontSize',10,'FontWeight','bold');
    end
    text(0.02,0.97,'(d)','Units','normalized','FontSize',13,'FontWeight','bold', ...
        'VerticalAlignment','top','BackgroundColor','w','Margin',2);
end
save_fig_pdf(fig4,'results_wholebody');
fprintf('\n[plots pb_analyses] 4 figures exported\n');
end

% ========================================================================
function plots_monte_carlo_impl(campaign, P, K)
fapf = P.fapf;
N_list = campaign.N_list; n = campaign.n_seeds;
C = {[0 0.45 0.74],[0.85 0.33 0.10],[0.93 0.69 0.13]};
set(0,'DefaultAxesFontSize',11); set(0,'DefaultTextFontSize',11);
set(0,'DefaultLineLineWidth',1.8);

fig1 = figure('Name','MC summary','Color','w','Position',[50 50 1500 480]);
subplot(1,3,1); hold on; grid on; box on;
ok_pct = 100*arrayfun(@(i) mean(campaign.results{i}.ok),1:numel(N_list));
wn_pct = 100*arrayfun(@(i) mean(campaign.results{i}.warn),1:numel(N_list));
fl_pct = 100*arrayfun(@(i) mean(campaign.results{i}.fail),1:numel(N_list));
b = bar([ok_pct(:),wn_pct(:),fl_pct(:)],'stacked');
b(1).FaceColor = [0.20 0.70 0.30]; b(2).FaceColor = [0.95 0.75 0.20]; b(3).FaceColor = [0.85 0.20 0.20];
set(gca,'XTickLabel',arrayfun(@(x) sprintf('$N=%d$',x),N_list,'UniformOutput',false),'TickLabelInterpreter','latex');
ylabel('Percentage [\%]','Interpreter','latex'); ylim([0 110]);
legend({'OK','WARN','FAIL'},'Interpreter','latex','Location','best','FontSize',8);
title('(a) Outcome by number of obstacles','Interpreter','latex','FontWeight','normal');
subplot(1,3,2); hold on; grid on; box on;
all_rho = [];
for i = 1:numel(N_list), all_rho = [all_rho; campaign.results{i}.rho_qr]; end
histogram(all_rho,12,'FaceColor',[0.30 0.60 0.90],'EdgeColor','k');
xline(fapf.d_s,'r--','LineWidth',2.0); xline(fapf.obs_radius,'k--','LineWidth',1.4);
xlabel('$\min \rho_{\min}^{q_r}$ [m]','Interpreter','latex'); ylabel('Frequency','Interpreter','latex');
title('(b) Achieved clearance distribution','Interpreter','latex','FontWeight','normal');
subplot(1,3,3); hold on; grid on; box on;
for i = 1:numel(N_list)
    R = campaign.results{i};
    scatter(R.rho_nom, R.rho_qr, 55, C{i},'filled','MarkerEdgeColor','k','DisplayName',sprintf('$N=%d$',N_list(i)));
end
yline(fapf.d_s,'r--','LineWidth',1.8); xline(fapf.d_s,'r--','LineWidth',1.8,'HandleVisibility','off');
xlabel('$\rho_{\min}^{\mathrm{nom}}$ [m] (baseline)','Interpreter','latex');
ylabel('$\rho_{\min}^{q_r}$ [m] (PB planner)','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',8);
title('(c) Baseline vs PB planner','Interpreter','latex','FontWeight','normal');
save_fig_pdf(fig1,'results_monte_carlo');

fig2 = figure('Name','MC worst cases','Color','w','Position',[80 80 1500 480]);
for i = 1:numel(N_list)
    R = campaign.results{i};
    [~, s_w] = min(R.rho_qr);
    r = R.traj{s_w};
    t_star_w = R.t_star{s_w};
    subplot(1,3,i); hold on; grid on; box on;
    for j = 1:size(r.obstacles_pos_init,2)
        o_init = r.obstacles_pos_init(:,j);
        o_final = r.obstacles_pos(:,j);
        v_j = r.obstacles_vel(:,j);
        t_star_j = t_star_w(j);
        o_tstar = o_init + t_star_j*v_j;
        k_cp_j = r.k_cp_list(j);
        cp_traj = zeros(length(r.t),3);
        for kk = 1:length(r.t)
            cp_k = K.control_points(r.q_0(:,kk)',P.robot,P.fapf);
            cp_traj(kk,:) = cp_k.pos(:,k_cp_j)';
        end
        plot3(cp_traj(:,1),cp_traj(:,2),cp_traj(:,3),':','Color',[0.10 0.65 0.20],'LineWidth',1.5,'HandleVisibility','off');
        d_approach = o_tstar - o_init;
        quiver3(o_init(1),o_init(2),o_init(3),d_approach(1),d_approach(2),d_approach(3),0, ...
            'Color',[0.10 0.65 0.20],'LineWidth',3.0,'MaxHeadSize',2.5,'HandleVisibility','off');
        d_overshoot = o_final - o_tstar;
        if norm(d_overshoot) > 1e-3
            quiver3(o_tstar(1),o_tstar(2),o_tstar(3),d_overshoot(1),d_overshoot(2),d_overshoot(3),0, ...
                'Color',[0.60 0.85 0.65],'LineWidth',1.5,'MaxHeadSize',1.5,'HandleVisibility','off');
        end
        plot3(o_init(1),o_init(2),o_init(3),'o','MarkerSize',6, ...
            'MarkerEdgeColor',[0.10 0.65 0.20],'MarkerFaceColor','w','LineWidth',1.6,'HandleVisibility','off');
        plot3(o_tstar(1),o_tstar(2),o_tstar(3),'d','MarkerSize',8, ...
            'MarkerFaceColor',[0.85 0.10 0.10],'MarkerEdgeColor','k','LineWidth',0.8,'HandleVisibility','off');
        [Xs,Ys,Zs] = sphere(20);
        surf(o_tstar(1)+fapf.d_s*Xs, o_tstar(2)+fapf.d_s*Ys, o_tstar(3)+fapf.d_s*Zs, ...
            'FaceAlpha',0.20,'EdgeColor','none','FaceColor','r','HandleVisibility','off');
    end
    plot3(r.x_nominal(:,1),r.x_nominal(:,2),r.x_nominal(:,3),'k--','LineWidth',2.5,'DisplayName','Nominal EE');
    add_dir_arrows(r.x_nominal,[0.35 0.35 0.35],5);
    plot3(r.x_modified(:,1),r.x_modified(:,2),r.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Modified EE (PB)');
    add_dir_arrows(r.x_modified,[0.00 0.20 0.65],8);
    xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
    zlabel('$Z$ [m]','Interpreter','latex');
    t_str = strtrim(sprintf('%.1f, ', t_star_w));
    title(sprintf('$N=%d$, seed %d\n$\\rho_{q_r}=%.3f$ m, $t^*=[%s]$ s',N_list(i),1000*i+s_w,R.rho_qr(s_w),t_str(1:end-1)), ...
        'Interpreter','latex','FontSize',10);
    view(45,30); axis equal;
    if i == 1
        hN = plot3(nan,nan,nan,'k--','LineWidth',2.5,'DisplayName','Nominal EE');
        hM = plot3(nan,nan,nan,'b-','LineWidth',2.5,'DisplayName','Modified EE');
        hCp = plot3(nan,nan,nan,':','Color',[0.10 0.65 0.20],'LineWidth',1.5,'DisplayName','Target CP Path');
        hA = quiver3(nan,nan,nan,0,0,0,0,'Color',[0.10 0.65 0.20],'LineWidth',3.0,'MaxHeadSize',2.5,'DisplayName','Approach');
        hO = quiver3(nan,nan,nan,0,0,0,0,'Color',[0.60 0.85 0.65],'LineWidth',1.5,'MaxHeadSize',1.5,'DisplayName','Overshoot');
        hC = plot3(nan,nan,nan,'d','MarkerSize',8,'MarkerFaceColor',[0.85 0.10 0.10],'MarkerEdgeColor','k','DisplayName','Collision ($t^*$)');
        legend([hN,hM,hCp,hA,hO,hC],'Location','best','FontSize',7.5,'Interpreter','latex');
        delete([hN hM hCp hA hO hC]);
    end
end
save_fig_pdf(fig2,'results_monte_carlo_worst');

fig3 = figure('Name','MC distributions','Color','w','Position',[110 110 1500 480]);
subplot(1,3,1); hold on; grid on; box on;
all_r = []; grp = [];
for i = 1:numel(N_list)
    R = campaign.results{i};
    all_r = [all_r; R.rho_qr];
    grp = [grp; i*ones(n,1)];
end
boxplot(all_r,grp,'Labels',arrayfun(@(x) sprintf('N=%d',x),N_list,'UniformOutput',false));
yline(fapf.d_s,'r--','LineWidth',2); yline(fapf.obs_radius,'k--','LineWidth',1.4);
ylabel('$\rho_{\min}^{q_r}$ [m]','Interpreter','latex');
xlabel('Number of obstacles','Interpreter','latex');
title('(a) Clearance distribution','Interpreter','latex','FontWeight','normal');
subplot(1,3,2); hold on; grid on; box on;
for i = 1:numel(N_list)
    [f,x] = ecdf(campaign.results{i}.rho_qr);
    stairs(x,f,'LineWidth',2,'Color',C{i},'DisplayName',sprintf('N=%d',N_list(i)));
end
yline(fapf.d_s,'r--','LineWidth',2,'HandleVisibility','off');
xlabel('$\rho_{\min}^{q_r}$ [m]','Interpreter','latex'); ylabel('Empirical CDF','Interpreter','latex');
legend('Interpreter','latex','Location','best','FontSize',9);
title('(b) Cumulative distribution','Interpreter','latex','FontWeight','normal');
subplot(1,3,3); hold on; grid on; box on;
ok_L = zeros(1,4); tot_L = zeros(1,4);
for i = 1:numel(N_list)
    R = campaign.results{i};
    for s = 1:n
        for L = R.link_cp{s}
            if L >= 3
                tot_L(L) = tot_L(L) + 1;
                if R.ok(s), ok_L(L) = ok_L(L) + 1; end
            end
        end
    end
end
pct = 100*ok_L ./ max(tot_L,1);
bb = bar(1:4,pct,0.55,'FaceColor','flat');
cmap = [0.80 0.20 0.20; 0.90 0.55 0.15; 0.30 0.65 0.85; 0.20 0.65 0.30];
for L = 1:4, bb.CData(L,:) = cmap(L,:); end
ylim([0 110]); set(gca,'XTick',1:4,'XTickLabel',arrayfun(@(L) sprintf('Link %d',L),1:4,'UniformOutput',false));
ylabel('OK rate [\%]','Interpreter','latex'); xlabel('CP link collided','Interpreter','latex');
for L = 1:4
    if tot_L(L) > 0
        text(L,pct(L)+3,sprintf('%d/%d',ok_L(L),tot_L(L)),'HorizontalAlignment','center','FontSize',9,'FontWeight','bold');
    else
        text(L,3,'n/a','HorizontalAlignment','center','FontSize',9,'Color',[0.5 0.5 0.5]);
    end
end
title('(c) Success rate by CP link (exposed only)','Interpreter','latex','FontWeight','normal');
save_fig_pdf(fig3,'results_monte_carlo_distribution');
fprintf('\n[plots monte_carlo] figures exported\n');
end

% ========================================================================
function plots_stress_test_impl(P, K, D, TR, PL, campaign, results_static, results_dynamic) %#ok<INUSD>
set(0,'DefaultAxesFontSize',11); set(0,'DefaultTextFontSize',11);
set(0,'DefaultLineLineWidth',1.8);
if ~isempty(campaign)
    fapf = P.fapf;
    N_list = campaign.N_list;
    colores = {[0 0.45 0.74],[0.85 0.33 0.10],[0.93 0.69 0.13]};
    fig1 = figure('Name','STRESS-1','Color','w','Position',[50 50 1400 650]);
    subplot(1,3,1); hold on; grid on; box on;
    ok_rate = zeros(numel(N_list),1); warn_rate = zeros(numel(N_list),1); fail_rate = zeros(numel(N_list),1);
    for iN = 1:numel(N_list)
        r = campaign.results{iN};
        ok_rate(iN) = 100*mean(r.success);
        warn_rate(iN) = 100*mean(r.success_phys & ~r.success);
        fail_rate(iN) = 100*mean(~r.success_phys);
    end
    b = bar([ok_rate,warn_rate,fail_rate],'stacked');
    b(1).FaceColor = [0.2 0.7 0.3]; b(2).FaceColor = [0.95 0.75 0.2]; b(3).FaceColor = [0.85 0.2 0.2];
    set(gca,'XTickLabel',arrayfun(@(x) sprintf('$N=%d$',x),N_list,'UniformOutput',false),'TickLabelInterpreter','latex');
    ylabel('Success rate [\%]','Interpreter','latex'); ylim([0 110]);
    legend({'OK','WARN','FAIL'},'Location','best','FontSize',9,'Interpreter','latex');
    title('Classification by $N$','Interpreter','latex');
    subplot(1,3,2); hold on; grid on; box on;
    all_rho = [];
    for iN = 1:numel(N_list), all_rho = [all_rho; campaign.results{iN}.rho_qr]; end
    histogram(all_rho,12,'FaceColor',[0.3 0.6 0.9],'EdgeColor','k');
    yline(fapf.d_s,'r--','LineWidth',2.5,'Label',sprintf('$d_s = %.2f$ m',fapf.d_s), ...
        'LabelHorizontalAlignment','left','Interpreter','latex');
    yline(fapf.obs_radius,'k--','LineWidth',1.5,'Label',sprintf('$r_{\\mathrm{obs}} = %.2f$ m',fapf.obs_radius), ...
        'LabelHorizontalAlignment','left','Interpreter','latex');
    xlabel('$\rho_{\min}^{q_r}$ [m]','Interpreter','latex'); ylabel('Frequency','Interpreter','latex');
    title(sprintf('Distribution (min $= %.4f$ m)', min(all_rho)),'Interpreter','latex');
    subplot(1,3,3); hold on; grid on; box on;
    for iN = 1:numel(N_list)
        r = campaign.results{iN};
        scatter(r.rho_nom, r.rho_qr, 80, colores{iN},'filled', ...
            'MarkerEdgeColor','k','DisplayName',sprintf('$N=%d$',N_list(iN)));
    end
    yline(fapf.d_s,'r--','LineWidth',2,'Label',sprintf('$d_s = %.2f$',fapf.d_s), ...
        'LabelHorizontalAlignment','left','Interpreter','latex');
    xline(fapf.d_s,'r--','LineWidth',2,'HandleVisibility','off');
    xlabel('$\rho_{\min}^{\mathrm{nom}}$ [m]','Interpreter','latex');
    ylabel('$\rho_{\min}^{q_r}$ [m]','Interpreter','latex');
    title('Nominal vs reference','Interpreter','latex');
    legend('Location','best','FontSize',9,'Interpreter','latex');
    xlim([0 0.5]); ylim([0 0.5]);
    save_fig_pdf(fig1,'results_monte_carlo');

    fig2 = figure('Name','STRESS-2','Color','w','Position',[100 100 1500 550]);
    for iN = 1:numel(N_list)
        r_all = campaign.results{iN};
        [~, s_worst] = min(r_all.rho_qr);
        r = r_all.traj{s_worst};
        subplot(1,3,iN); hold on; grid on; box on;
        for j = 1:size(r.obstacles_pos,2)
            o_final = r.obstacles_pos(:,j);
            plot3(o_final(1),o_final(2),o_final(3),'ks','MarkerSize',12,'MarkerFaceColor',[1 0.4 0.4]);
            [Xs,Ys,Zs] = sphere(20);
            surf(o_final(1)+fapf.d_s*Xs,o_final(2)+fapf.d_s*Ys,o_final(3)+fapf.d_s*Zs, ...
                'FaceAlpha',0.2,'EdgeColor','none','FaceColor','r','HandleVisibility','off');
        end
        plot3(r.x_nominal(:,1),r.x_nominal(:,2),r.x_nominal(:,3),'k--','LineWidth',2.5,'DisplayName','Nominal');
        plot3(r.x_modified(:,1),r.x_modified(:,2),r.x_modified(:,3),'b-','LineWidth',2.5,'DisplayName','Modified');
        xlabel('$X$ [m]','Interpreter','latex'); ylabel('$Y$ [m]','Interpreter','latex');
        zlabel('$Z$ [m]','Interpreter','latex');
        title(sprintf('$N=%d$, seed %d',N_list(iN),100*iN+s_worst),'Interpreter','latex');
        view(45,30); axis equal;
        if iN == 1, legend('Location','best','FontSize',9,'Interpreter','latex'); end
    end
    sgtitle('Worst case of each $N$ (randomized obstacles)','Interpreter','latex');
    save_fig_pdf(fig2,'results_monte_carlo_worst');
else
    fprintf('  [skip] Monte Carlo campaign not executed\n');
end
plot_integrated_validation(results_static, results_dynamic, P, TR);
fprintf('\n[plots stress_test] figures exported\n');
end

function plot_integrated_validation(results_static, results_dynamic, P, TR)
fapf = P.fapf; %#ok<NASGU>
tau_max_vec = TR.tau_max(:);
if ~(isfield(results_static,'E2') && isfield(results_dynamic,'E4') && isfield(results_dynamic,'E4_current'))
    fprintf('  [skip] integrated validation: need E1, E3, E4c results\n');
    return;
end
r1 = results_static.E2;
r3 = results_dynamic.E4;
r4 = results_dynamic.E4_current;
scenarios = {r1,r3,r4};
names = {'E1 (static)','E3 (2 obs.)','E4 (2 obs. + current)'};
fprintf('\n========================================\n');
fprintf('   INTEGRATED VALIDATION (E1 / E3 / E4)\n');
fprintf('========================================\n');
fprintf('%-30s | %-10s | %-11s | %-11s | %-10s\n','Scenario','RMSE [rad]','min rho_q','min rho_qr','max|tau|');
fprintf('-------------------------------|------------|------------|------------|-----------\n');
metrics = zeros(3,4);
for i = 1:3
    r = scenarios{i};
    e = r.q_r - r.q;
    rmse = sqrt(mean(e(:).^2));
    rho_q  = min(r.rho_min_q);
    rho_qr = min(r.rho_min_qr);
    tmax   = max(abs(r.tau(:)));
    metrics(i,:) = [rmse, rho_q, rho_qr, tmax];
    fprintf('%-30s | %10.4f | %10.4f | %10.4f | %10.4f\n',names{i},rmse,rho_q,rho_qr,tmax);
end
fprintf('========================================\n');
fig3 = figure('Name','INTEGRATED','Color','w','Position',[150 150 1400 900]);
for i = 1:3
    r = scenarios{i};
    e_norm   = vecnorm(r.q_r - r.q, 2, 1);
    tau_norm = vecnorm(r.tau, 2, 1);
    tau_max_m = repmat(tau_max_vec, 1, length(r.t));
    sat_mask = any(abs(r.tau) >= tau_max_m - 1e-6, 1);
    subplot(3,3,(i-1)*3+1); hold on; grid on; box on;
    h1 = plot(r.t,r.rho_min_qr,'b-','LineWidth',2);
    h2 = plot(r.t,r.rho_min_q,'r-','LineWidth',2);
    h3 = plot(r.t,r.rho_min_nom,'k--','LineWidth',1.2);
    h4 = yline(fapf.d_s,'r:','LineWidth',2);
    if i == 1
        title('Clearance','Interpreter','latex');
        legend([h1 h2 h3 h4],{'$\rho_{\min}^{q_r}$','$\rho_{\min}^{q}$','Nominal','$d_s$'}, ...
            'Location','best','FontSize',8,'Interpreter','latex');
    end
    ylabel(names{i},'Interpreter','latex','FontWeight','bold');
    ylim([0 max(0.7, 1.1*max(r.rho_min_qr))]);
    if i == 3, xlabel('$t$ [s]','Interpreter','latex'); end
    subplot(3,3,(i-1)*3+2); hold on; grid on; box on;
    plot(r.t, e_norm,'b-','LineWidth',2);
    if i == 1, title('Tracking error','Interpreter','latex'); end
    if i == 3, xlabel('$t$ [s]','Interpreter','latex'); end
    if i == 3, ylabel('$\|q_r - q\|$ [rad]','Interpreter','latex'); end
    subplot(3,3,(i-1)*3+3); hold on; grid on; box on;
    plot(r.t, tau_norm,'b-','LineWidth',2);
    yline(norm(tau_max_vec),'r--','LineWidth',1.5);
    if any(sat_mask), plot(r.t(sat_mask), tau_norm(sat_mask),'rx','MarkerSize',6); end
    if i == 1, title('Torque norm','Interpreter','latex'); end
    if i == 3, xlabel('$t$ [s]','Interpreter','latex'); end
    if i == 3, ylabel('$\|\tau\|$ [$\mathrm{N\cdot m}$]','Interpreter','latex'); end
end
annotation('textbox',[0.15 0.01 0.7 0.04], ...
    'String',sprintf('$\\rho_{\\min}^{q}$: %.4f | %.4f | %.4f m      RMSE: %.4f | %.4f | %.4f rad', ...
        metrics(1,2),metrics(2,2),metrics(3,2),metrics(1,1),metrics(2,1),metrics(3,1)), ...
    'Interpreter','latex','EdgeColor','k','BackgroundColor','w', ...
    'FontSize',10,'FontWeight','bold','HorizontalAlignment','center');
sgtitle('Integrated validation: planner + controller in closed loop','Interpreter','latex');
save_fig_pdf(fig3,'results_integrated');
end

% ========================================================================
function add_obstacle_direction_arrow(r)
if ~isfield(r,'obstacles_vel') || isempty(r.obstacles_vel), return; end
if ~isfield(r,'obstacles_pos') || isempty(r.obstacles_pos), return; end
arrow_len = 0.20;
N_obs = size(r.obstacles_vel, 2);
for j = 1:N_obs
    v = r.obstacles_vel(:,j);
    if norm(v) < 1e-9, continue; end
    u = v / norm(v);
    o = r.obstacles_pos(:,j);
    quiver3(o(1),o(2),o(3), arrow_len*u(1),arrow_len*u(2),arrow_len*u(3),0, ...
        'Color',[0.13 0.55 0.13],'LineWidth',2.0,'MaxHeadSize',0.5,'HandleVisibility','off');
end
end

function add_dir_arrows(xyz, color, n_arrows)
N = size(xyz,1); if N < 20, return; end
idx = round(linspace(round(0.15*N), round(0.85*N), n_arrows)); L = 0.08;
for ii = idx
    if ii+1 > N, continue; end
    p0 = xyz(ii,:); d = xyz(ii+1,:) - xyz(ii,:); nd = norm(d);
    if nd < 1e-9, continue; end
    d = d / nd;
    quiver3(p0(1),p0(2),p0(3), L*d(1),L*d(2),L*d(3),0, ...
        'Color',color,'LineWidth',1.8,'MaxHeadSize',1.2,'HandleVisibility','off');
end
end
