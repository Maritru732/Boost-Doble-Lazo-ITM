clear; clc; close all;
%% 1. Parametros
Vin = 12;  Vo = 24;  Po = 6;  fsw = 31250;
L   = 220e-6;          % [H]
C   = 330e-6;          % [F]
RL  = 0.10;            % resistencia del inductor [Ohm] -> MEDIRLA
Rds = 0.023;           % RDS(on) IRF3710 [Ohm]
r   = RL + Rds;        % resistencia serie total (boost sincrono)

Io = Po/Vo;  R = Vo^2/Po;  D = 1 - Vin/Vo;  IL = Io/(1-D);
fprintf('R = %.2f Ohm   D = %.4f   IL = %.3f A   r = %.3f Ohm\n', R, D, IL, r);

%% 2. Modelo completo de pequena senal (2o orden)
A  = [-r/L, -(1-D)/L; (1-D)/C, -1/(R*C)];
Bd = [Vo/L; -IL/C];
G_all = tf(ss(A, Bd, eye(2), [0;0]));
G_id  = G_all(1,1);          % iL/d  completa
G_Gvd = G_all(2,1);          % vo/d  completa
disp('G_id completa:');  zpk(G_id)
disp('G_vd completa:');  zpk(G_Gvd)

figure('Name','Lugares geometricos','Color','w');
subplot(2,1,1); rlocus(G_id);  title('G_{id}: fase minima (siempre estable)');
subplot(2,1,2); rlocus(G_Gvd); title('G_{vd}: fase no minima (RHPZ)');

%% 3. Modelos reducidos de 1er orden (separacion de dinamicas)
s = tf('s');
p_i  = r/L;                        % polo lazo interno
Gid_red = (Vo/L)/(s + p_i);        % vo constante
p_v  = 1/(R*C);                    % polo lazo externo
G_vi = ((1-D)/C)/(s + p_v);        % iL como entrada
disp('Planta reducida lazo interno:'); zpk(Gid_red)
disp('Planta reducida lazo externo:'); zpk(G_vi)

%% 4. Diseno PI por cancelacion polo-cero
fci = 800;   wci = 2*pi*fci;       % ancho de banda corriente
wcv = wci/5;                       % ancho de banda voltaje

% Lazo de corriente
Kp_i = wci/(Vo/L);
Ki_i = Kp_i*p_i;                   % cero del PI = polo de la planta
Ci   = Kp_i + Ki_i/s;

% Lazo de voltaje
Kp_v = wcv/((1-D)/C);
Ki_v = Kp_v*p_v;
Cv   = Kp_v + Ki_v/s;

fprintf('\n===== GANANCIAS PI =====\n');
fprintf('Lazo corriente: Kp_i = %.5f   Ki_i = %.3f   (cero en %.1f rad/s)\n', Kp_i, Ki_i, Ki_i/Kp_i);
fprintf('Lazo voltaje:   Kp_v = %.5f   Ki_v = %.3f   (cero en %.2f rad/s)\n', Kp_v, Ki_v, Ki_v/Kp_v);

% Lazos sobre modelos reducidos (cancelacion exacta)
Li_red = minreal(Ci*Gid_red);      % -> wci/s
Lv_red = minreal(Cv*G_vi);         % -> wcv/s
disp('Ci*Gid_red tras cancelar:'); zpk(Li_red)
disp('Cv*Gvi tras cancelar:');     zpk(Lv_red)

%% 5. Graficas de cancelacion polo-cero
figure('Name','Cancelacion lazo de corriente','Color','w');
subplot(1,2,1); pzplot(Gid_red,'b', Ci,'r'); grid on;
legend('Planta G_{id,red}','PI C_i','Location','best');
title('Polo de la planta (x) bajo el cero del PI (o)');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);
subplot(1,2,2); pzplot(Li_red,'k'); grid on;
title('C_i G_{id,red} = \omega_{ci}/s');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);

figure('Name','Cancelacion lazo de voltaje','Color','w');
subplot(1,2,1); pzplot(G_vi,'b', Cv,'r'); grid on;
legend('Planta G_{vi}','PI C_v','Location','best');
title('Polo de la planta (x) bajo el cero del PI (o)');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);
subplot(1,2,2); pzplot(Lv_red,'k'); grid on;
title('C_v G_{vi} = \omega_{cv}/s');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);

%% 6. Verificacion sobre la planta COMPLETA (2o orden)
Li = Ci*G_id;                            % lazo interno real
Ti = minreal(feedback(Li, 1));           % iL/iL*
Gv_cas = minreal(G_Gvd*feedback(Ci, G_id));   % vo/iL* = Gvd*Ci/(1+Ci*Gid)
Lv = Cv*Gv_cas;
Tv = minreal(feedback(Lv, 1));           % vo/vo*

figure('Name','Margenes en planta completa','Color','w');
subplot(1,2,1); margin(Li); grid on;
subplot(1,2,2); margin(Lv); grid on;

figure('Name','Polos y ceros en lazo cerrado','Color','w');
subplot(1,2,1); pzplot(Ti,'k'); grid on; title('T_i (lazo cerrado corriente)');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);
subplot(1,2,2); pzplot(Tv,'k'); grid on; title('T_v (lazo cerrado voltaje)');
set(findall(gca,'Type','line'),'MarkerSize',12,'LineWidth',2);

%% 7. Comparacion sin control vs con control (normalizadas a 1)
figure('Name','Sin control vs con control','Color','w');
subplot(2,1,1);
step(G_id/dcgain(G_id),'b', Ti,'r', 0.1); grid on;
legend('Sin control: i_L/d','Con control: i_L/i_L^*','Location','best');
title('Corriente del inductor');
subplot(2,1,2);
step(G_Gvd/dcgain(G_Gvd),'b', Tv,'r', 0.1); grid on;
legend('Sin control: v_o/d','Con control: v_o/v_o^*','Location','best');
title('Tension de salida');

figure('Name','Respuesta con control (zoom)','Color','w');
subplot(2,1,1); step(Ti, 0.02); grid on; title('T_i con control');
subplot(2,1,2); step(Tv, 0.03); grid on; title('T_v con control');

disp('Lazo de voltaje en lazo cerrado:'); stepinfo(Tv)
mi = allmargin(Li); mv = allmargin(Lv);
fprintf('PM corriente = %.1f deg   PM voltaje = %.1f deg\n', mi.PhaseMargin(end), mv.PhaseMargin(end));