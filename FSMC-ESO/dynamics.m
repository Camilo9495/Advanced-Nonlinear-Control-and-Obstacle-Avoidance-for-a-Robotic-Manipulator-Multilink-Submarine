function [M, C, G, F, tau_h_drag] = dynamics(q, qd, P, uncertainty_factor)
%% DYNAMICS - Reduced-order 4-DOF model with thesis parameters.

    if nargin < 4
        uncertainty_factor = 1.0;
    end

    n = P.n;

    m_unc     = P.m       * uncertainty_factor;
    I_total_u = P.I_total * uncertainty_factor;
    V_unc     = P.V_disp  * uncertainty_factor;
    Fb_unc    = P.F_b     * uncertainty_factor;
    cd_unc    = P.cd_drag * uncertainty_factor;

    % 1. Diagonal inertia
    M = diag(I_total_u);

    % 2. Coriolis/centrifugal (reduced)
    C = zeros(n, n);
    C(1,2) =  0.1  * sin(q(1)) * qd(2) * uncertainty_factor;
    C(2,1) = -0.1  * sin(q(1)) * qd(1) * uncertainty_factor;
    C(2,3) =  0.05 * cos(q(2)-q(3)) * qd(3) * uncertainty_factor;
    C(3,2) = -0.05 * cos(q(2)-q(3)) * qd(2) * uncertainty_factor;

    % 3. Restoring torque
    G = zeros(n, 1);
    G(2) = -Fb_unc(2) * (P.L(2)/2) * cos(q(2));
    G(3) = -Fb_unc(3) * (P.L(3)/2) * cos(q(3)) ...
           -Fb_unc(2) *  P.L(2)      * cos(q(2));
    G(4) = -Fb_unc(4) * (P.L(4)/2) * cos(q(4));

    % 4. Viscous friction
    F = 0.5 * qd * uncertainty_factor;

    % 5. Quadratic drag with relative velocity
    if isfield(P, 'qd_current')
        qd_cur = P.qd_current;
    else
        qd_cur = zeros(n, 1);
    end
    qd_rel     = qd - qd_cur;
    tau_h_drag = cd_unc .* abs(qd_rel) .* qd_rel;
end
