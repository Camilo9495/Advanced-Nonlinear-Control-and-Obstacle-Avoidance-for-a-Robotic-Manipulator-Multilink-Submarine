function D = dynamics_fapf_solo(K)
D.K        = K;
D.M_rigid  = @dyn_M_rigid;
D.M_added  = @dyn_M_added;
D.C        = @dyn_C;
D.G        = @dyn_G;
D.F        = @dyn_F;
D.tau_h    = @dyn_tau_h;
D.full     = @dyn_full;
D.verify   = @dyn_verify;
end

function M_r = dyn_M_rigid(q, p)
n = p.n; L = p.L; m = p.m; I = p.I;
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
th2=q2; th3=q2+q3; th4=q2+q3+q4;
Rz     = [cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
Rz_dot = [-sin(q1),-cos(q1),0; cos(q1),-sin(q1),0; 0,0,0];
cm = cell(1,4);
cm{1} = [0;0;L(1)/2];
cm{2} = [0;0;L(1)] + (L(2)/2)*[sin(th2);0;cos(th2)];
cm{3} = [0;0;L(1)] + L(2)*[sin(th2);0;cos(th2)] + (L(3)/2)*[sin(th3);0;cos(th3)];
cm{4} = [0;0;L(1)] + L(2)*[sin(th2);0;cos(th2)] + L(3)*[sin(th3);0;cos(th3)] ...
        + (L(4)/2)*[sin(th4);0;cos(th4)];
Jv = cell(1,4);
Jv{1} = zeros(3,4); Jv{1}(:,1) = Rz_dot * cm{1};
Jv{2} = zeros(3,4); Jv{2}(:,1) = Rz_dot * cm{2};
Jv{2}(:,2) = Rz * ((L(2)/2)*[cos(th2);0;-sin(th2)]);
Jv{3} = zeros(3,4); Jv{3}(:,1) = Rz_dot * cm{3};
Jv{3}(:,2) = Rz * ( L(2)*[cos(th2);0;-sin(th2)] + (L(3)/2)*[cos(th3);0;-sin(th3)] );
Jv{3}(:,3) = Rz * ((L(3)/2)*[cos(th3);0;-sin(th3)]);
Jv{4} = zeros(3,4); Jv{4}(:,1) = Rz_dot * cm{4};
Jv{4}(:,2) = Rz * ( L(2)*[cos(th2);0;-sin(th2)] + L(3)*[cos(th3);0;-sin(th3)] + (L(4)/2)*[cos(th4);0;-sin(th4)] );
Jv{4}(:,3) = Rz * ( L(3)*[cos(th3);0;-sin(th3)] + (L(4)/2)*[cos(th4);0;-sin(th4)] );
Jv{4}(:,4) = Rz * ((L(4)/2)*[cos(th4);0;-sin(th4)]);
M_r = zeros(n,n);
for i = 1:n, M_r = M_r + m(i) * (Jv{i}' * Jv{i}); end
for i = 1:n, M_r(i,i) = M_r(i,i) + I(i); end
M_r = (M_r + M_r') / 2;
end

function M_a = dyn_M_added(~, h)
M_a = diag(h.M_added_diag);
end

function C = dyn_C(q, q_dot, p, M_r)
if nargin < 4, M_r = dyn_M_rigid(q, p); end
n = p.n; delta = 1e-6;
dM_dq = zeros(n,n,n);
for k = 1:n
    qp = q; qp(k) = q(k) + delta;
    qm = q; qm(k) = q(k) - delta;
    dM_dq(:,:,k) = (dyn_M_rigid(qp,p) - dyn_M_rigid(qm,p))/(2*delta);
end
C = zeros(n,n);
for i = 1:n
    for j = 1:n
        c_ij = 0;
        for k = 1:n
            G_ijk = 0.5*(dM_dq(i,j,k) + dM_dq(i,k,j) - dM_dq(j,k,i));
            c_ij = c_ij + G_ijk * q_dot(k);
        end
        C(i,j) = c_ij;
    end
end
end

function G = dyn_G(q, p, b)
n = p.n; L = p.L;
F_rest_z = b.F_b(:);
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
th2=q2; th3=q2+q3; th4=q2+q3+q4;
Rz     = [cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
Rz_dot = [-sin(q1),-cos(q1),0; cos(q1),-sin(q1),0; 0,0,0];
cm = cell(1,4);
cm{1} = [0;0;L(1)/2];
cm{2} = [0;0;L(1)] + (L(2)/2)*[sin(th2);0;cos(th2)];
cm{3} = [0;0;L(1)] + L(2)*[sin(th2);0;cos(th2)] + (L(3)/2)*[sin(th3);0;cos(th3)];
cm{4} = [0;0;L(1)] + L(2)*[sin(th2);0;cos(th2)] + L(3)*[sin(th3);0;cos(th3)] ...
        + (L(4)/2)*[sin(th4);0;cos(th4)];
G = zeros(n,1);
for i = 1:n
    Jv_i = zeros(3,4);
    switch i
        case 1
            Jv_i(:,1) = Rz_dot * cm{i};
        case 2
            Jv_i(:,1) = Rz_dot * cm{i};
            Jv_i(:,2) = Rz * ((L(2)/2)*[cos(th2);0;-sin(th2)]);
        case 3
            Jv_i(:,1) = Rz_dot * cm{i};
            Jv_i(:,2) = Rz * ( L(2)*[cos(th2);0;-sin(th2)] + (L(3)/2)*[cos(th3);0;-sin(th3)] );
            Jv_i(:,3) = Rz * ((L(3)/2)*[cos(th3);0;-sin(th3)]);
        case 4
            Jv_i(:,1) = Rz_dot * cm{i};
            Jv_i(:,2) = Rz * ( L(2)*[cos(th2);0;-sin(th2)] + L(3)*[cos(th3);0;-sin(th3)] + (L(4)/2)*[cos(th4);0;-sin(th4)] );
            Jv_i(:,3) = Rz * ( L(3)*[cos(th3);0;-sin(th3)] + (L(4)/2)*[cos(th4);0;-sin(th4)] );
            Jv_i(:,4) = Rz * ((L(4)/2)*[cos(th4);0;-sin(th4)]);
    end
    G = G + Jv_i' * [0; 0; F_rest_z(i)];
end
end

function F = dyn_F(q_dot, ~)
friction_coef = 0.01;
F = friction_coef * q_dot(:);
end

function tau_h = dyn_tau_h(q, q_dot, v_c, p, h)
n = p.n; L = p.L;
tau_h = zeros(n,1);
v_c_mag = norm(v_c);
for i = 1:n
    tau_drag = (1/8)*h.rho*h.C_d(i)*h.D_drag(i)*L(i)^4 * abs(q_dot(i))*q_dot(i);
    if v_c_mag > 1e-9
        tau_c = 0.5 * h.rho * h.C_d(i) * h.D_drag(i) * L(i)^3 * v_c_mag^2;
    else
        tau_c = 0;
    end
    tau_h(i) = tau_drag + tau_c;
end
end

function q_ddot = dyn_full(q, q_dot, tau, v_c, p, h, b)
M_r = dyn_M_rigid(q, p);
M_a = dyn_M_added([], h);
M   = M_r + M_a;
C   = dyn_C(q, q_dot, p, M_r);
G   = dyn_G(q, p, b);
F   = dyn_F(q_dot, p);
t_h = dyn_tau_h(q, q_dot, v_c, p, h);
q_ddot = M \ (tau - C*q_dot - G - F - t_h);
end

function dyn_verify(p, h)
fprintf('=== VERIFICACION DE PROPIEDADES DINAMICAS ===\n');
q_tests = [0,0,0,0; pi/4,pi/2,pi/4,pi/4; pi/2,pi/4,pi/3,pi/6; -pi/3,pi/3,-pi/4,pi/2];
fprintf('1. M(q) positiva definida:\n');
for k = 1:size(q_tests,1)
    q = q_tests(k,:);
    M = dyn_M_rigid(q,p) + dyn_M_added([],h);
    fprintf('   q = [%5.2f,%5.2f,%5.2f,%5.2f] -> eig min = %.6f\n', q, min(eig(M)));
    assert(min(eig(M)) > 0, 'M(q) no PD');
end
fprintf('2. Skew-symmetry M_dot - 2C:\n');
q = [pi/4, pi/2, pi/4, pi/4];
q_dot = [0.5, 0.3, -0.2, 0.1];
delta = 1e-6;
M_a = dyn_M_added([],h);
M_dot = zeros(4,4);
for k = 1:4
    qp = q; qp(k)=q(k)+delta;
    qm = q; qm(k)=q(k)-delta;
    M_dot = M_dot + ((dyn_M_rigid(qp,p)+M_a) - (dyn_M_rigid(qm,p)+M_a))/(2*delta) * q_dot(k);
end
C = dyn_C(q, q_dot, p, dyn_M_rigid(q,p));
S = M_dot - 2*C;
fprintf('   ||S + S^T|| = %.6e\n', norm(S+S','fro'));
fprintf('3. Cota de M(q):\n');
lam_min = inf; lam_max = 0;
for k = 1:100
    q = (rand(1,4)-0.5)*2*pi;
    M = dyn_M_rigid(q,p) + dyn_M_added([],h);
    e = eig(M);
    lam_min = min(lam_min, min(e));
    lam_max = max(lam_max, max(e));
end
fprintf('   lambda_min = %.6f, lambda_max = %.6f\n', lam_min, lam_max);
fprintf('=== VERIFICACION COMPLETA ===\n');
end
