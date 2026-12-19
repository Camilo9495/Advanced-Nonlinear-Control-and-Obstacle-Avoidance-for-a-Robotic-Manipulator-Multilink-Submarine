function K = kinematics_fapf_solo()
K.forward        = @fk_forward;
K.jacobian       = @fk_jacobian;
K.control_points = @fk_control_points;
K.jacobian_cp    = @fk_jacobian_cp;
K.workspace_check= @fk_workspace_check;
end

function [x, x_all] = fk_forward(q, p)
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
L = p.L;
th2=q2; th3=q2+q3; th4=q2+q3+q4;
p1=[0;0;L(1)];
p2=p1 + L(2)*[sin(th2);0;cos(th2)];
p3=p2 + L(3)*[sin(th3);0;cos(th3)];
p4=p3 + L(4)*[sin(th4);0;cos(th4)];
Rz=[cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
x_all=[Rz*[0;0;0], Rz*p1, Rz*p2, Rz*p3, Rz*p4];
x = x_all(:,end);
end

function J = fk_jacobian(q, p)
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
L = p.L;
th2=q2; th3=q2+q3; th4=q2+q3+q4;
p1=[0;0;L(1)];
p2=p1 + L(2)*[sin(th2);0;cos(th2)];
p3=p2 + L(3)*[sin(th3);0;cos(th3)];
p4=p3 + L(4)*[sin(th4);0;cos(th4)];
dp_dq2 = L(2)*[cos(th2);0;-sin(th2)] + L(3)*[cos(th3);0;-sin(th3)] + L(4)*[cos(th4);0;-sin(th4)];
dp_dq3 = L(3)*[cos(th3);0;-sin(th3)] + L(4)*[cos(th4);0;-sin(th4)];
dp_dq4 = L(4)*[cos(th4);0;-sin(th4)];
Rz     = [cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
Rz_dot = [-sin(q1),-cos(q1),0; cos(q1),-sin(q1),0; 0,0,0];
dp_dq1 = Rz_dot * p4;
J = [dp_dq1, Rz*dp_dq2, Rz*dp_dq3, Rz*dp_dq4];
end

function cp = fk_control_points(q, p, fapf)
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
L = p.L;
th2=q2; th3=q2+q3; th4=q2+q3+q4;
p1=[0;0;L(1)];
p2=p1 + L(2)*[sin(th2);0;cos(th2)];
p3=p2 + L(3)*[sin(th3);0;cos(th3)];
p4=p3 + L(4)*[sin(th4);0;cos(th4)];
ls = [zeros(3,1), p1, p2, p3];
le = [p1, p2, p3, p4];
Rz=[cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
n = p.n; M_i = fapf.M_i;
cp.pos  = zeros(3, n*M_i);
cp.link = zeros(1, n*M_i);
cp.frac = zeros(1, n*M_i);
idx = 0;
for i = 1:n
    for k = 1:M_i
        idx = idx + 1;
        fr = fapf.l_frac(k);
        pt = ls(:,i) + fr*(le(:,i) - ls(:,i));
        cp.pos(:,idx) = Rz * pt;
        cp.link(idx) = i;
        cp.frac(idx) = fr;
    end
end
end

function J_cp = fk_jacobian_cp(q, p, cp_index, cp)
delta = 1e-6;
J_cp = zeros(3,4);
for j = 1:4
    qp = q; qp(j) = q(j) + delta;
    qm = q; qm(j) = q(j) - delta;
    pt_p = cp_position(qp, p, cp_index, cp);
    pt_m = cp_position(qm, p, cp_index, cp);
    J_cp(:,j) = (pt_p - pt_m) / (2*delta);
end
end

function pt = cp_position(q, p, cp_index, cp)
q1=q(1); q2=q(2); q3=q(3); q4=q(4);
L = p.L;
th2=q2; th3=q2+q3; th4=q2+q3+q4;
p1=[0;0;L(1)];
p2=p1 + L(2)*[sin(th2);0;cos(th2)];
p3=p2 + L(3)*[sin(th3);0;cos(th3)];
p4=p3 + L(4)*[sin(th4);0;cos(th4)];
ls = [zeros(3,1), p1, p2, p3];
le = [p1, p2, p3, p4];
i_link = cp.link(cp_index);
fr = cp.frac(cp_index);
pt_local = ls(:,i_link) + fr*(le(:,i_link) - ls(:,i_link));
Rz=[cos(q1),-sin(q1),0; sin(q1),cos(q1),0; 0,0,1];
pt = Rz * pt_local;
end

function ws = fk_workspace_check(p)
ws.reach_max = p.L(1) + sum(p.L(2:4));
ws.reach_min = p.L(1);
ws.sphere_radius = ws.reach_max;
ws.base_position = [0; 0; 0];
fprintf('=== VERIFICACION DEL WORKSPACE ===\n');
fprintf('Alcance maximo: %.4f m\n', ws.reach_max);
fprintf('Alcance minimo: %.4f m\n', ws.reach_min);
fprintf('Radio de la esfera de trabajo: %.4f m\n', ws.sphere_radius);
end
