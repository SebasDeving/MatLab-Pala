%% =========================================================
%  SIMULACIÓN DINÁMICA: CHASIS MÓVIL CON SUSPENSIÓN
%  Pala excavadora 2D – Library V7.16
%  Sistema con 3 GDL en el chasis + Fuerzas de suspensión
% =========================================================

clear; clc; close all;

%% =========================================================
%  DECLARACIÓN DE VARIABLES SIMBÓLICAS
% =========================================================

syms t real

% Variables generalizadas (posición) - 15 variables (5 cuerpos × 3 GDL)
syms x1 y1 phi1 x2 y2 phi2 x3 y3 phi3 x4 y4 phi4 x5 y5 phi5 real

% Variables de velocidad
syms x1dot y1dot phi1dot real
syms x2dot y2dot phi2dot real
syms x3dot y3dot phi3dot real
syms x4dot y4dot phi4dot real
syms x5dot y5dot phi5dot real

% Variables de aceleración
syms x1ddot y1ddot phi1ddot real

%% =========================================================
%  PARÁMETROS FÍSICOS DEL SISTEMA
% =========================================================

% Masa y geometría del chasis
m_chasis = 5000;      % kg - Masa del chasis
I_chasis = 8000;      % kg·m² - Momento de inercia
g = 9.81;             % m/s² - Gravedad

% Geometría de las ruedas (distancias desde centro de masa del chasis)
L_front = 4.5;        % m - Distancia a rueda delantera
L_rear = 4.5;         % m - Distancia a rueda trasera
r_rueda = 1.4;        % m - Radio de las ruedas

% Parámetros de suspensión
k_susp  = 50000;      % N/m - Rigidez del muelle vertical
c_susp  = 8000;       % N·s/m - Amortiguación vertical
c_horiz = 5000;       % N·s/m - Amortiguación horizontal (freno)

% Nivel del suelo
y_suelo = 0;          % m

%% =========================================================
%  DEFINICIÓN DEL MODELO (Library V7.16)
% =========================================================

Model = struct();

% Variables del sistema (15 variables)
Model.System_variables = {
    'x1'; 'y1'; 'phi1';    % Cuerpo 1: Chasis (LIBRE - 3 GDL)
    'x2'; 'y2'; 'phi2';    % Cuerpo 2: Brazo principal
    'x3'; 'y3'; 'phi3';    % Cuerpo 3: Brazo secundario
    'x4'; 'y4'; 'phi4';    % Cuerpo 4: Cucharón
    'x5'; 'y5'; 'phi5'     % Cuerpo 5: Componente adicional
};

% RESTRICCIONES: ¡Eliminadas las 3 del chasis fijo!
% Antes era: x1=x1_0, y1=y1_0, phi1=phi1_0
% Ahora el chasis está completamente LIBRE
Model.Constraints = {
    % Aquí irían restricciones entre otros cuerpos articulados
    % Por simplicidad, asumimos que los otros cuerpos están controlados
};

% DRIVERS: Movimientos controlados
Model.Drivers = {
    'phi2';    % Ángulo del brazo principal (fijo o controlado)
    'phi3';    % Ángulo del brazo secundario
    'phi4';    % Ángulo del cucharón
    'phi5';    % Componente adicional
    'x2';      % Posición de otros cuerpos (simplificado)
    'y2';
    'x3';
    'y3';
    'x4';
    'y4';
    'x5';
    'y5'
};

% El chasis (x1, y1, phi1) NO tiene drivers → Son grados de libertad

fprintf('========================================\n');
fprintf('CONFIGURACIÓN DEL MODELO\n');
fprintf('========================================\n');
fprintf('Variables totales: %d\n', length(Model.System_variables));
fprintf('Restricciones eliminadas (chasis): 3\n');
fprintf('Drivers (otros cuerpos): %d\n', length(Model.Drivers));
fprintf('Grados de libertad del CHASIS: 3\n');
fprintf('  → x1  (desplazamiento horizontal)\n');
fprintf('  → y1  (desplazamiento vertical)\n');
fprintf('  → φ1  (rotación)\n\n');

%% =========================================================
%  CÁLCULO DE FUERZAS DE SUSPENSIÓN
% =========================================================

% Posiciones de los puntos de contacto de las ruedas (en coordenadas globales)
% Rueda delantera (a la izquierda)
x_rueda_front = @(x1, phi1) x1 - L_front*cos(phi1);
y_rueda_front = @(y1, phi1) y1 - L_front*sin(phi1);

% Rueda trasera (a la derecha)
x_rueda_rear = @(x1, phi1) x1 + L_rear*cos(phi1);
y_rueda_rear = @(y1, phi1) y1 + L_rear*sin(phi1);

% Velocidades de los puntos de contacto
vx_front = @(x1dot, phi1, phi1dot) x1dot + L_front*sin(phi1)*phi1dot;
vy_front = @(y1dot, phi1, phi1dot) y1dot - L_front*cos(phi1)*phi1dot;

vx_rear = @(x1dot, phi1, phi1dot) x1dot - L_rear*sin(phi1)*phi1dot;
vy_rear = @(y1dot, phi1, phi1dot) y1dot + L_rear*cos(phi1)*phi1dot;

% FUERZAS DE SUSPENSIÓN

% Rueda delantera
F_front_y = @(y1, phi1, y1dot, phi1dot) ...
    -k_susp * (y_rueda_front(y1, phi1) - (y_suelo + r_rueda)) ...
    -c_susp * vy_front(y1dot, phi1, phi1dot);

F_front_x = @(x1dot, phi1, phi1dot) ...
    -c_horiz * vx_front(x1dot, phi1, phi1dot);

% Rueda trasera
F_rear_y = @(y1, phi1, y1dot, phi1dot) ...
    -k_susp * (y_rueda_rear(y1, phi1) - (y_suelo + r_rueda)) ...
    -c_susp * vy_rear(y1dot, phi1, phi1dot);

F_rear_x = @(x1dot, phi1, phi1dot) ...
    -c_horiz * vx_rear(x1dot, phi1, phi1dot);

%% =========================================================
%  ECUACIONES DE MOVIMIENTO (Newton-Euler)
% =========================================================

% Las ecuaciones para el chasis son:
% m·ẍ₁ = F_front_x + F_rear_x
% m·ÿ₁ = F_front_y + F_rear_y - m·g
% I·φ̈₁ = M_front + M_rear

% Donde los momentos son:
% M_front = L_front·(F_front_y·cos(φ₁) + F_front_x·sin(φ₁))
% M_rear = -L_rear·(F_rear_y·cos(φ₁) + F_rear_x·sin(φ₁))

% Sistema de EDOs
odefun = @(t, q) ecuaciones_movimiento(t, q, ...
    m_chasis, I_chasis, g, L_front, L_rear, ...
    F_front_x, F_front_y, F_rear_x, F_rear_y);

%% =========================================================
%  CONDICIONES INICIALES
% =========================================================

% Estado inicial: [x1, y1, phi1, x1dot, y1dot, phi1dot]
% Posición inicial del chasis
x1_0 = 0;           % m
y1_0 = 3.0;         % m - Altura inicial (elevado sobre el suelo)
phi1_0 = 0;         % rad

% Velocidades iniciales
x1dot_0 = 0;        % m/s
y1dot_0 = 0;        % m/s (se dejará caer)
phi1dot_0 = 0;      % rad/s

% Vector de estado inicial
q0 = [x1_0; y1_0; phi1_0; x1dot_0; y1dot_0; phi1dot_0];

%% =========================================================
%  SIMULACIÓN NUMÉRICA
% =========================================================

fprintf('Iniciando simulación dinámica...\n');
fprintf('Condiciones iniciales:\n');
fprintf('  x1  = %.2f m\n', x1_0);
fprintf('  y1  = %.2f m\n', y1_0);
fprintf('  φ1  = %.2f°\n', rad2deg(phi1_0));
fprintf('\nEl chasis caerá bajo gravedad y la suspensión\n');
fprintf('amortiguará el impacto...\n\n');

% Tiempo de simulación
t_span = [0 5];     % 5 segundos
options = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);

% Resolver EDOs
tic;
[T, Q] = ode45(odefun, t_span, q0, options);
tiempo_calculo = toc;

fprintf('✓ Simulación completada en %.2f segundos\n', tiempo_calculo);
fprintf('  Puntos calculados: %d\n\n', length(T));

% Extraer resultados
x1_sim = Q(:,1);
y1_sim = Q(:,2);
phi1_sim = Q(:,3);
x1dot_sim = Q(:,4);
y1dot_sim = Q(:,5);
phi1dot_sim = Q(:,6);

%% =========================================================
%  ANIMACIÓN DE RESULTADOS
% =========================================================

fprintf('Generando animación...\n');

% Geometría base de la excavadora (COMPLETA - Primera Fase)
% --- Cabina y chasis (rojo) ---
cabina_x_base = [4 3.5 3.5 3.0 3.0 5 5 6 6.5 9 9.5 13.8 13.8 12.5 10 10 5 4];
cabina_y_base = [2 1.7 1.5 1.5 2.1 4.5 5 5 7 7 5.5 5.2 2.3 1.8 1.8 1.3 1.3 2];

% --- Ruedas ---
theta = linspace(0, 2*pi, 100);
rueda_trasera_x_base = 13 + r_rueda*cos(theta);
rueda_trasera_y_base = 1.2 + r_rueda*sin(theta);
rueda_delantera_x_base = 4 + r_rueda*cos(theta);
rueda_delantera_y_base = 1.2 + r_rueda*sin(theta);

% --- Brazo principal (verde) ---
brazo1_x_base = [5.9 4.5 3.5 3 2.5 2 2 2.3 2.3 2 1.5 1 1 1.3 3.5 4.6 4.7 4.7 5.9 5.9];
brazo1_y_base = [4.9 4.9 4 4.5 4 4 3.6 3.6 3.1 2.6 2 1.6 1.2 1.2 3.2 4 4 4.4 4.4 4.9];

% --- Sostenedor Verde ---
SostenedorVerde_x_base = [4 5 5.1 4.2 4];
SostenedorVerde_y_base = [2.4 3.4 3.1 2.1 2.4];

% --- Brazo secundario (azul) - Parte 1 ---
brazo2a_x_base = [4 5.7 6 4.4];
brazo2a_y_base = [1.6 3.4 3 1.4];

% --- Brazo secundario (azul) - Parte 2 ---
brazo2b_x_base = [1.6 1.5 2 3.8 4 1.6];
brazo2b_y_base = [2 2.1 4 6 5.7 2];

% --- Sostenedor Rojo ---
SostenedorRojo_x_base = [4.5 3.3 3.3 4.5];
SostenedorRojo_y_base = [4.6 4.6 4.8 4.8];

% --- Cucharón (magenta) ---
cucharon_x_base = [1.3 1.3 1 0.5 0 1 1.3];
cucharon_y_base = [1.2 2.4 2.6 2.6 1 1 1.2];

% --- Sostenedor Magenta ---
SostenedorMagenta_x_base = [2.5 1 1 2.5 2.5];
SostenedorMagenta_y_base = [2.2 2.2 2.3 2.3 2.2];

% --- Sostenedor Negro ---
SostenedorNegro_x_base = [4.5 2.5 2.5 4.5 4.5];
SostenedorNegro_y_base = [5.5 5.5 5.7 5.7 5.5];

% Centro de rotación
cx = mean(cabina_x_base);
cy = mean(cabina_y_base);

% Figura de animación
fig = figure('Position', [100 50 1600 900], 'Color', 'w');

% Configurar video (opcional)
% v = VideoWriter('excavadora_suspension.mp4', 'MPEG-4');
% v.FrameRate = 30;
% open(v);

% Submuestrear para animación más rápida
paso_anim = max(1, floor(length(T)/300));
indices_anim = 1:paso_anim:length(T);

for idx = 1:length(indices_anim)
    i = indices_anim(idx);
    
    % Posición y orientación actual
    x_actual = x1_sim(i);
    y_actual = y1_sim(i);
    phi_actual = phi1_sim(i);
    
    % Matriz de rotación
    R = [cos(phi_actual) -sin(phi_actual); 
         sin(phi_actual) cos(phi_actual)];
    
    % Función de transformación
    transformar = @(x, y) R * [x - cx; y - cy] + [cx + x_actual; cy + y_actual];
    
    % Transformar toda la geometría
    cabina_t = transformar(cabina_x_base, cabina_y_base);
    rueda_t_t = transformar(rueda_trasera_x_base, rueda_trasera_y_base);
    rueda_d_t = transformar(rueda_delantera_x_base, rueda_delantera_y_base);
    brazo1_t = transformar(brazo1_x_base, brazo1_y_base);
    sostVerde_t = transformar(SostenedorVerde_x_base, SostenedorVerde_y_base);
    brazo2a_t = transformar(brazo2a_x_base, brazo2a_y_base);
    brazo2b_t = transformar(brazo2b_x_base, brazo2b_y_base);
    sostRojo_t = transformar(SostenedorRojo_x_base, SostenedorRojo_y_base);
    sostMag_t = transformar(SostenedorMagenta_x_base, SostenedorMagenta_y_base);
    sostNegro_t = transformar(SostenedorNegro_x_base, SostenedorNegro_y_base);
    cucharon_t = transformar(cucharon_x_base, cucharon_y_base);
    
    % Posiciones de las ruedas
    pos_rueda_d = transformar(4, 1.2);
    pos_rueda_t = transformar(13, 1.2);
    
    % Graficar
    clf;
    
    % Subplot 1: Animación
    subplot(2,2,[1 3]);
    hold on; axis equal; grid on;
    xlim([-5 20]); ylim([-2 10]);
    title(sprintf('Simulación Dinámica - Tiempo: %.2f s', T(i)), 'FontSize', 14, 'FontWeight', 'bold');
    xlabel('X (m)'); ylabel('Y (m)');
    
    % Suelo
    fill([-5 20 20 -5], [-2 -2 y_suelo y_suelo], [0.85 0.85 0.7], 'EdgeColor', 'k', 'LineWidth', 1.5);
    plot([-5 20], [y_suelo y_suelo], 'k', 'LineWidth', 3);
    
    % Excavadora completa (TODOS los componentes)
    fill(cabina_t(1,:), cabina_t(2,:), [1 0.3 0.3], 'EdgeColor', 'r', 'LineWidth', 2.5);
    fill(rueda_t_t(1,:), rueda_t_t(2,:), [1 0.4 0.3], 'EdgeColor', 'r', 'LineWidth', 2);
    fill(rueda_d_t(1,:), rueda_d_t(2,:), [0.2 0.2 0.2], 'EdgeColor', 'k', 'LineWidth', 2);
    plot(brazo1_t(1,:), brazo1_t(2,:), 'g', 'LineWidth', 2);
    plot(sostVerde_t(1,:), sostVerde_t(2,:), 'g', 'LineWidth', 2);
    plot(brazo2a_t(1,:), brazo2a_t(2,:), 'b', 'LineWidth', 2);
    plot(brazo2b_t(1,:), brazo2b_t(2,:), 'b', 'LineWidth', 2);
    plot(sostRojo_t(1,:), sostRojo_t(2,:), 'r', 'LineWidth', 2);
    plot(sostMag_t(1,:), sostMag_t(2,:), 'm', 'LineWidth', 2);
    plot(sostNegro_t(1,:), sostNegro_t(2,:), 'k', 'LineWidth', 1);
    plot(cucharon_t(1,:), cucharon_t(2,:), 'm', 'LineWidth', 2);
    
    % SUSPENSIÓN VERTICAL (Muelle + Amortiguador) - AZUL
    % Dibuja muelles en zigzag
    n_espiras = 8;
    altura_muelle_d = pos_rueda_d(2) - y_suelo;
    altura_muelle_t = pos_rueda_t(2) - y_suelo;
    
    % Muelle rueda delantera
    y_muelle = linspace(y_suelo, pos_rueda_d(2), n_espiras*2);
    x_muelle_d = pos_rueda_d(1) + 0.2*sin(linspace(0, n_espiras*2*pi, n_espiras*2));
    plot(x_muelle_d, y_muelle, 'b', 'LineWidth', 3);
    plot([pos_rueda_d(1) pos_rueda_d(1)], [y_suelo y_suelo+0.2], 'b', 'LineWidth', 5);
    plot([pos_rueda_d(1) pos_rueda_d(1)], [pos_rueda_d(2)-0.2 pos_rueda_d(2)], 'b', 'LineWidth', 5);
    
    % Muelle rueda trasera
    y_muelle = linspace(y_suelo, pos_rueda_t(2), n_espiras*2);
    x_muelle_t = pos_rueda_t(1) + 0.2*sin(linspace(0, n_espiras*2*pi, n_espiras*2));
    plot(x_muelle_t, y_muelle, 'b', 'LineWidth', 3);
    plot([pos_rueda_t(1) pos_rueda_t(1)], [y_suelo y_suelo+0.2], 'b', 'LineWidth', 5);
    plot([pos_rueda_t(1) pos_rueda_t(1)], [pos_rueda_t(2)-0.2 pos_rueda_t(2)], 'b', 'LineWidth', 5);
    
    % AMORTIGUADORES HORIZONTALES (Freno) - ROJO
    % Rueda delantera - amortiguador horizontal
    y_amort = pos_rueda_d(2) + 0.3;
    plot([pos_rueda_d(1)-1.5 pos_rueda_d(1)], [y_amort y_amort], 'r', 'LineWidth', 4);
    rectangle('Position', [pos_rueda_d(1)-0.8, y_amort-0.15, 0.6, 0.3], ...
              'FaceColor', [1 0.3 0.3], 'EdgeColor', 'r', 'LineWidth', 2);
    plot(pos_rueda_d(1)-1.5, y_amort, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
    
    % Rueda trasera - amortiguador horizontal
    y_amort = pos_rueda_t(2) + 0.3;
    plot([pos_rueda_t(1)-1.5 pos_rueda_t(1)], [y_amort y_amort], 'r', 'LineWidth', 4);
    rectangle('Position', [pos_rueda_t(1)-0.8, y_amort-0.15, 0.6, 0.3], ...
              'FaceColor', [1 0.3 0.3], 'EdgeColor', 'r', 'LineWidth', 2);
    plot(pos_rueda_t(1)-1.5, y_amort, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
    
    % Centro de masa
    plot(x_actual, y_actual, 'ro', 'MarkerSize', 15, 'MarkerFaceColor', 'r');
    
    % Leyenda de componentes
    text(-4, 9, 'SUSPENSIÓN:', 'FontSize', 11, 'FontWeight', 'bold', 'BackgroundColor', 'w');
    text(-4, 8.5, '● Vertical (azul): Muelle + Amortiguador', 'FontSize', 9, 'Color', 'b');
    text(-4, 8.0, '● Horizontal (rojo): Amortiguador (FRENO)', 'FontSize', 9, 'Color', 'r');
    
    % Subplot 2: Posiciones
    subplot(2,2,2);
    plot(T(1:i), x1_sim(1:i), 'b', 'LineWidth', 2); hold on;
    plot(T(1:i), y1_sim(1:i), 'r', 'LineWidth', 2);
    grid on;
    xlabel('Tiempo (s)'); ylabel('Posición (m)');
    title('Desplazamientos del Chasis');
    legend('x_1 (horizontal)', 'y_1 (vertical)', 'Location', 'best');
    xlim([0 t_span(2)]); ylim([-1 max(y1_sim)+1]);
    
    % Subplot 3: Velocidades y ángulo
    subplot(2,2,4);
    plot(T(1:i), rad2deg(phi1_sim(1:i)), 'g', 'LineWidth', 2); 
    grid on;
    xlabel('Tiempo (s)'); ylabel('Ángulo (°)');
    title('Rotación del Chasis');
    xlim([0 t_span(2)]);
    
    drawnow;
    % writeVideo(v, getframe(fig));  % Descomentar para grabar video
end

% close(v);  % Cerrar video

fprintf('✓ Animación completada\n\n');

%% =========================================================
%  ANÁLISIS DE RESULTADOS
% =========================================================

fprintf('========================================\n');
fprintf('RESULTADOS DE LA SIMULACIÓN\n');
fprintf('========================================\n');
fprintf('Posición final del chasis:\n');
fprintf('  x1  = %.3f m\n', x1_sim(end));
fprintf('  y1  = %.3f m (altura sobre suelo)\n', y1_sim(end));
fprintf('  φ1  = %.3f°\n', rad2deg(phi1_sim(end)));
fprintf('\nVelocidad final:\n');
fprintf('  vx  = %.4f m/s\n', x1dot_sim(end));
fprintf('  vy  = %.4f m/s\n', y1dot_sim(end));
fprintf('  ω   = %.4f rad/s\n', phi1dot_sim(end));
fprintf('========================================\n');

%% =========================================================
%  FUNCIÓN DE ECUACIONES DE MOVIMIENTO
% =========================================================

function dqdt = ecuaciones_movimiento(t, q, m, I, g, L_f, L_r, F_fx, F_fy, F_rx, F_ry)
    % Extraer estado actual
    x1 = q(1);
    y1 = q(2);
    phi1 = q(3);
    x1dot = q(4);
    y1dot = q(5);
    phi1dot = q(6);
    
    % Calcular fuerzas de suspensión
    Ffx = F_fx(x1dot, phi1, phi1dot);
    Ffy = F_fy(y1, phi1, y1dot, phi1dot);
    Frx = F_rx(x1dot, phi1, phi1dot);
    Fry = F_ry(y1, phi1, y1dot, phi1dot);
    
    % Ecuaciones de Newton-Euler
    % Fuerza horizontal total
    Fx_total = Ffx + Frx;
    
    % Fuerza vertical total
    Fy_total = Ffy + Fry - m*g;
    
    % Momento total respecto al centro de masa
    M_front = L_f * (Ffy*cos(phi1) + Ffx*sin(phi1));
    M_rear = -L_r * (Fry*cos(phi1) + Frx*sin(phi1));
    M_total = M_front + M_rear;
    
    % Aceleraciones
    x1ddot = Fx_total / m;
    y1ddot = Fy_total / m;
    phi1ddot = M_total / I;
    
    % Vector derivada
    dqdt = [x1dot; y1dot; phi1dot; x1ddot; y1ddot; phi1ddot];
end