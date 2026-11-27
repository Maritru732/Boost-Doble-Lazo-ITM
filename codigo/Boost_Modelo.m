clear; clc; close all;
%% 1. Definicion de Parametros Nominales del Sistema Boost
Vin = 12         % Tension de entrada [V]
Vo = 24          % Tension de salida [V]
Po = 6          % Potencia nominal [W]
fsw = 31250       % Frecuencia de conmutacion [Hz]
L = 220e-6       % Inductancia [H]
C = 330e-6       % Capacitancia de salida [F]

% Calculos analiticos previos
Io = Po / Vo;                 % Corriente de salida [A]
R = Vo^2 / Po;                % Resistencia de carga equivalente [Ohm]
D = 1 - (Vin / Vo);           % Ciclo de trabajo nominal (0.6667)
IL = Io / (1 - D);            % Corriente media del inductor [A]

fprintf('--- PARAMETROS CALCULADOS ---\n');
fprintf('Resistencia de Carga R = %.2f Ohm\n', R);
fprintf('Ciclo de Trabajo D = %.4f (%.2f%%)\n', D, D*100);
fprintf('Corriente del Inductor IL = %.2f A\n\n', IL);

%% 2. Representacion en Espacio de Estados (Modelo Lineal de Pequena Senal)
% Vector de estado x = [i_L; v_o], Entrada u = d (perturbacion del ciclo de trabajo)
A = [ 0,              -(1-D)/L;
      (1-D)/C,        -1/(R*C) ]
Bd = [ Vo/L;
      -IL/C ]
C_ss = [ 1, 0;    % Salida 1: Corriente del inductor i_L
         0, 1 ]   % Salida 2: Tension de salida v_o
D_ss = [ 0;
         0 ]

%% 3. Obtencion de Funciones de Transferencia
sys_boost = ss(A, Bd, C_ss, D_ss);
G_all = tf(sys_boost);

% CORRECCION: Usar indexacion (fila, columna) para extraer las plantas
G_id  = G_all(1,1);  % Relacion i_L(s) / d(s)  (Lazo Interno)
G_Gvd = G_all(2,1);  % Relacion v_o(s) / d(s)  (Analisis / RHPZ)

disp('--- FUNCION DE TRANSFERENCIA LAZO INTERNO: G_id(s) ---');
disp(G_id);
disp('--- FUNCION DE TRANSFERENCIA CICLO A TENSION: G_vd(s) ---');
disp(G_Gvd);

% Visualizacion de Respuestas al Escalon (Lazo Abierto)
figure('Name','Respuestas en Lazo Abierto - Convertidor Boost','Color','w');
subplot(2,1,1);
step(0.01 * G_id);
grid on;
title('Respuesta de la Corriente del Inductor i_L ante un escalon en d');
subplot(2,1,2);
step(0.01 * G_Gvd);
grid on;
title('Respuesta de la Tension de Salida v_o ante un escalon en d');

figure('Name',"lugares geometricos");
subplot(2,1,1);
rlocus(G_id);
title("Gid");
hold on;
subplot(2,1,2);
rlocus(G_Gvd);
title("Gvd");

% Planta del Lazo Externo de Tension en Cascada (G_vi)
num_vi = [(1-D)/C];
den_vi = [1, 1/(R*C)];
G_vi = tf(num_vi, den_vi);
disp('FUNCION DE TRANSFERENCIA LAZO EXTERNO: G_vi(s)');
disp(G_vi);