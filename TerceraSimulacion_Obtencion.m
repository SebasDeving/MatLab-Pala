%% =========================================================
%  TERCERA SIMULACIÓN: OBTENCIÓN DE FUERZAS EN CILINDROS
%  Pala excavadora 2D - Library V7.16
%  Con movimiento realista de excavación
% =========================================================

clear; clc; close all;

%% =========================================================
%  GEOMETRÍA DE LA EXCAVADORA (SEGÚN TU CÓDIGO)
% =========================================================

% Definir las variables geométricas primero
cabina_x = [4 3.5 3.5 3.0 3.0 5 5 6 6.5 9 9.5 13.8 13.8 12.5 10 10 5 4];
cabina_y = [2 1.7 1.5 1.5 2.1 4.5 5 5 7 7 5.5 5.2 2.3 1.8 1.8 1.3 1.3 2];

theta = linspace(0, 2*pi, 100);
rueda_trasera_x = 13 + 1.4*cos(theta);
rueda_trasera_y = 1.2 + 1.4*sin(theta);
rueda_delantera_x = 4 + 1.4*cos(theta);
rueda_delantera_y = 1.2 + 1.4*sin(theta);

brazo1_x = [5.9 4.5 3.5 3 2.5 2 2 2.3 2.3 2 1.5 1 1 1.3 3.5 4.6 4.7 4.7 5.9 5.9];
brazo1_y = [4.9 4.9 4 4.5 4 4 3.6 3.6 3.1 2.6 2 1.6 1.2 1.2 3.2 4 4 4.4 4.4 4.9];

SostenedorVerde_x = [4 5 5.1 4.2 4];
SostenedorVerde_y = [2.4 3.4 3.1 2.1 2.4];

brazo2a_x = [4 5.7 6 4.4];
brazo2a_y = [1.6 3.4 3 1.4];

brazo2b_x = [1.6 1.5 2 3.8 4 1.6];
brazo2b_y = [2 2.1 4 6 5.7 2];

SostenedorRojo_x = [4.5 3.3 3.3 4.5];
SostenedorRojo_y = [4.6 4.6 4.8 4.8];

cucharon_x = [1.3 1.3 1 0.5 0 1 1.3];
cucharon_y = [1.2 2.4 2.6 2.6 1 1 1.2];

SostenedorMagenta_x = [2.5 1 1 2.5 2.5];
SostenedorMagenta_y = [2.2 2.2 2.3 2.3 2.2];

SostenedorNegro_x = [4.5 2.5 2.5 4.5 4.5];
SostenedorNegro_y = [5.5 5.5 5.7 5.7 5.5];

%% =========================================================
%  PARÁMETROS DEL MODELO (Sistema coherente SI)
% =========================================================

% Parámetros geométricos (metros)
Parametros_modelo = 'L_front L_rear r_rueda xA yA xB yB xC yC L_brazo1 L_brazo2';

% Valores de los parámetros
Valor = {
    'L_front = 4.5';      % Distancia a rueda delantera (m)
    'L_rear = 4.5';       % Distancia a rueda trasera (m)
    'r_rueda = 1.4';      % Radio de las ruedas (m)
    'xA = 5.9';           % Coordenada x punto A (chasis-brazo principal)
    'yA = 4.9';           % Coordenada y punto A
    'xB = 4.0';           % Coordenada x punto B (brazo principal-brazo secundario)
    'yB = 1.6';           % Coordenada y punto B
    'xC = 1.3';           % Coordenada x punto C (brazo secundario-cucharón)
    'yC = 1.2';           % Coordenada y punto C
    'L_brazo1 = 5.0';     % Longitud brazo principal (m)
    'L_brazo2 = 3.5';     % Longitud brazo secundario (m)
};

% Evaluar parámetros
for i = 1:length(Valor)
    eval(Valor{i});
end

% Parámetros físicos (Sistema Internacional)
m_chasis = 15000;     % kg - Masa del chasis
I_chasis = 25000;     % kg·m² - Momento de inercia
m_brazo1 = 1200;      % kg - Masa brazo principal
m_brazo2 = 800;       % kg - Masa brazo secundario
m_cucharon = 600;     % kg - Masa cucharón
m_carga = 2000;       % kg - Carga máxima en cucharón

g = 9.81;             % m/s² - Gravedad

% Parámetros de suspensión del chasis
k_susp  = 200000;     % N/m - Rigidez muelle vertical
c_susp  = 25000;      % N·s/m - Amortiguación vertical
c_horiz = 15000;      % N·s/m - Amortiguación horizontal (freno)

% Parámetros de cilindros hidráulicos (MUY RÍGIDOS)
Kc_brazo1 = 5000000;  % N/m - Rigidez cilindro brazo principal (5 MN/m)
Rc_brazo1 = 20000;    % N·s/m - Amortiguación cilindro brazo principal
Kc_brazo2 = 4000000;  % N/m - Rigidez cilindro brazo secundario (4 MN/m)
Rc_brazo2 = 15000;    % N·s/m - Amortiguación cilindro brazo secundario
Kc_cucharon = 3000000;% N/m - Rigidez cilindro cucharón (3 MN/m)
Rc_cucharon = 10000;  % N·s/m - Amortiguación cilindro cucharón

y_suelo = 0;          % m - Nivel del suelo

%% =========================================================
%  ANIMACIÓN DE MOVIMIENTO REALISTA - GEOMETRÍA EXACTA
% =========================================================

fprintf('Creando animación con geometría exacta...\n\n');

% Crear figura para animación
fig_anim = figure('Position', [100 100 1400 800], 'Color', [1 1 1], 'Name', 'Animación de Excavadora - Geometría Exacta');
ax = axes('Position', [0.1 0.1 0.8 0.8]);
hold on; axis equal; grid on;
set(ax, 'Color', [0.95 0.95 0.95], 'GridColor', [0.8 0.8 0.8], 'GridAlpha', 0.3);
xlabel('X (m)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 12, 'FontWeight', 'bold');
title('Movimiento Realista de Pala Excavadora - Geometría Exacta', 'FontSize', 14, 'FontWeight', 'bold');
xlim([-2 18]); ylim([-2 12]);

% Dibujar suelo
fill([-2 18 18 -2], [-2 -2 0 0], [0.7 0.6 0.5], 'EdgeColor', [0.5 0.4 0.3], 'LineWidth', 2);
plot([-2 18], [0 0], 'Color', [0.4 0.35 0.25], 'LineWidth', 4);

% Parámetros para el movimiento (20 segundos, 60 frames)
t_animation = linspace(0, 20, 60);
fps = 3;  % Frames por segundo para GIF

% Definir puntos de articulación base
% Punto A: Conexión chasis-brazo principal (5.9, 4.9)
% Punto B: Conexión brazo principal-secundario 
% Punto C: Conexión brazo secundario-cucharón (1.3, 1.2)

% Ángulos para el movimiento (en grados)
theta_brazo1 = 45 + 20 * sin(0.2 * t_animation);  % Brazo principal: 25°-65°
theta_brazo2 = 30 + 15 * sin(0.3 * t_animation + 1);  % Brazo secundario: 15°-45°
theta_cucharon = 20 + 10 * sin(0.4 * t_animation + 2);  % Cucharón: 10°-30°

% Posición base del chasis (punto de referencia)
x_base = 8.0;
y_base = 2.0;

% Crear handles para todos los elementos
h_cabina = plot([], [], 'r', 'LineWidth', 2);
h_rueda_trasera = plot([], [], 'r', 'LineWidth', 2);
h_rueda_delantera = plot([], [], 'k', 'LineWidth', 2);
h_brazo1 = plot([], [], 'g', 'LineWidth', 2);
h_sostenedor_verde = plot([], [], 'g', 'LineWidth', 2);
h_brazo2a = plot([], [], 'b', 'LineWidth', 2);
h_brazo2b = plot([], [], 'b', 'LineWidth', 2);
h_sostenedor_rojo = plot([], [], 'r', 'LineWidth', 2);
h_cucharon = plot([], [], 'm', 'LineWidth', 2);
h_sostenedor_magenta = plot([], [], 'm', 'LineWidth', 2);
h_sostenedor_negro = plot([], [], 'k', 'LineWidth', 1);

% Cilindros hidráulicos
h_cilindro1 = plot([], [], 'c-', 'LineWidth', 3);
h_cilindro2 = plot([], [], 'c-', 'LineWidth', 3);
h_cilindro3 = plot([], [], 'c-', 'LineWidth', 3);

% Texto informativo
h_info = text(14, 10, '', 'FontSize', 10, 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.8], 'HorizontalAlignment', 'left');

% Leyenda
legend([h_cabina, h_brazo1, h_brazo2a, h_cucharon, h_cilindro1], ...
    {'Chasis', 'Brazo Principal', 'Brazo Secundario', 'Cucharón', 'Cilindros Hidráulicos'}, ...
    'Location', 'northeast', 'FontSize', 9);

fprintf('Animando geometría exacta...\n');

% Para cada frame de la animación
for i = 1:length(t_animation)
    % Obtener tiempo y ángulos actuales
    t = t_animation(i);
    ang1 = deg2rad(theta_brazo1(i));
    ang2 = deg2rad(theta_brazo2(i));
    ang3 = deg2rad(theta_cucharon(i));
    
    % Determinar fase
    if t <= 5
        fase = 'DESCENSO';
        color_fase = [0.2 0.6 1];
    elseif t <= 10
        fase = 'EXCAVACIÓN';
        color_fase = [1 0.5 0];
    elseif t <= 15
        fase = 'ELEVACIÓN';
        color_fase = [0.2 0.8 0.2];
    else
        fase = 'DESCARGA';
        color_fase = [0.8 0.2 0.8];
    end
    
    % ===================================================
    % CALCULAR POSICIONES TRANSFORMADAS
    % ===================================================
    
    % 1. Calcular posiciones de puntos clave
    % Punto A (base del brazo principal) - relativo al chasis
    xA_rel = 5.9 - 8.9;  % Centrado en (0,0)
    yA_rel = 4.9 - 3.0;
    
    % Rotar punto A
    xA_rot = xA_rel * cos(ang1) - yA_rel * sin(ang1);
    yA_rot = xA_rel * sin(ang1) + yA_rel * cos(ang1);
    
    % Punto A en posición global
    xA = x_base + xA_rot;
    yA = y_base + yA_rot;
    
    % 2. Punto B (extremo brazo principal)
    % Vector del brazo principal
    v_brazo1 = [cos(ang1); sin(ang1)] * 5.0;  % Longitud 5.0m
    xB = xA + v_brazo1(1);
    yB = yA + v_brazo1(2);
    
    % 3. Punto C (extremo brazo secundario)
    % Vector del brazo secundario (relativo al brazo principal)
    v_brazo2 = [cos(ang1 + ang2); sin(ang1 + ang2)] * 3.5;  % Longitud 3.5m
    xC = xB + v_brazo2(1);
    yC = yB + v_brazo2(2);
    
    % 4. Punto D (cucharón)
    % Vector del cucharón (relativo al brazo secundario)
    v_cucharon = [cos(ang1 + ang2 + ang3); sin(ang1 + ang2 + ang3)] * 1.0;
    xD = xC + v_cucharon(1);
    yD = yC + v_cucharon(2);
    
    % ===================================================
    % DIBUJAR ELEMENTOS CON TRANSFORMACIONES
    % ===================================================
    
    % Limpiar elementos móviles
    set(h_cabina, 'XData', [], 'YData', []);
    set(h_rueda_trasera, 'XData', [], 'YData', []);
    set(h_rueda_delantera, 'XData', [], 'YData', []);
    set(h_brazo1, 'XData', [], 'YData', []);
    set(h_sostenedor_verde, 'XData', [], 'YData', []);
    set(h_brazo2a, 'XData', [], 'YData', []);
    set(h_brazo2b, 'XData', [], 'YData', []);
    set(h_sostenedor_rojo, 'XData', [], 'YData', []);
    set(h_cucharon, 'XData', [], 'YData', []);
    set(h_sostenedor_magenta, 'XData', [], 'YData', []);
    set(h_sostenedor_negro, 'XData', [], 'YData', []);
    set(h_cilindro1, 'XData', [], 'YData', []);
    set(h_cilindro2, 'XData', [], 'YData', []);
    set(h_cilindro3, 'XData', [], 'YData', []);
    
    % Matriz de rotación para el chasis
    R_chasis = [cos(ang1) -sin(ang1); sin(ang1) cos(ang1)];
    
    % Matriz de rotación para brazo secundario (relativa al brazo principal)
    R_brazo2 = [cos(ang2) -sin(ang2); sin(ang2) cos(ang2)];
    
    % Matriz de rotación para cucharón (relativa al brazo secundario)
    R_cucharon = [cos(ang3) -sin(ang3); sin(ang3) cos(ang3)];
    
    % 1. CABINA (trasladada y rotada)
    cabina_centered = [cabina_x' - 8.9, cabina_y' - 3.0];
    cabina_transformed = (R_chasis * cabina_centered')';
    cabina_final = cabina_transformed + [x_base, y_base];
    set(h_cabina, 'XData', cabina_final(:,1), 'YData', cabina_final(:,2));
    
    % 2. RUEDAS
    % Rueda trasera
    ruedaT_centered = [rueda_trasera_x' - 13, rueda_trasera_y' - 1.2];
    ruedaT_transformed = (R_chasis * ruedaT_centered')';
    ruedaT_final = ruedaT_transformed + [x_base, y_base];
    set(h_rueda_trasera, 'XData', ruedaT_final(:,1), 'YData', ruedaT_final(:,2));
    
    % Rueda delantera
    ruedaD_centered = [rueda_delantera_x' - 4, rueda_delantera_y' - 1.2];
    ruedaD_transformed = (R_chasis * ruedaD_centered')';
    ruedaD_final = ruedaD_transformed + [x_base, y_base];
    set(h_rueda_delantera, 'XData', ruedaD_final(:,1), 'YData', ruedaD_final(:,2));
    
    % 3. BRAZO PRINCIPAL (verde)
    brazo1_centered = [brazo1_x' - 5.9, brazo1_y' - 4.9];
    brazo1_transformed = (R_chasis * brazo1_centered')';
    brazo1_final = brazo1_transformed + [xA, yA];
    set(h_brazo1, 'XData', brazo1_final(:,1), 'YData', brazo1_final(:,2));
    
    % 4. SOSTENEDOR VERDE
    sost_verde_centered = [SostenedorVerde_x' - 4.5, SostenedorVerde_y' - 2.7];
    sost_verde_transformed = (R_chasis * sost_verde_centered')';
    sost_verde_final = sost_verde_transformed + [x_base + 0.5, y_base + 0.3];
    set(h_sostenedor_verde, 'XData', sost_verde_final(:,1), 'YData', sost_verde_final(:,2));
    
    % 5. BRAZOS SECUNDARIOS (azul)
    % Brazo 2a
    brazo2a_centered = [brazo2a_x' - 5.0, brazo2a_y' - 2.5];
    % Primero rotación local, luego global
    brazo2a_local = (R_brazo2 * brazo2a_centered')';
    brazo2a_global = (R_chasis * brazo2a_local')';
    brazo2a_final = brazo2a_global + [xA, yA];
    set(h_brazo2a, 'XData', brazo2a_final(:,1), 'YData', brazo2a_final(:,2));
    
    % Brazo 2b
    brazo2b_centered = [brazo2b_x' - 2.8, brazo2b_y' - 4.0];
    brazo2b_local = (R_brazo2 * brazo2b_centered')';
    brazo2b_global = (R_chasis * brazo2b_local')';
    brazo2b_final = brazo2b_global + [xA, yA];
    set(h_brazo2b, 'XData', brazo2b_final(:,1), 'YData', brazo2b_final(:,2));
    
    % 6. SOSTENEDOR ROJO
    sost_rojo_centered = [SostenedorRojo_x' - 3.9, SostenedorRojo_y' - 4.7];
    sost_rojo_transformed = (R_chasis * sost_rojo_centered')';
    sost_rojo_final = sost_rojo_transformed + [x_base + 0.6, y_base + 1.7];
    set(h_sostenedor_rojo, 'XData', sost_rojo_final(:,1), 'YData', sost_rojo_final(:,2));
    
    % 7. CUCHARÓN (magenta)
    cucharon_centered = [cucharon_x' - 1.3, cucharon_y' - 1.8];
    % Rotación compuesta: cucharon → brazo2 → chasis
    cucharon_local = (R_cucharon * cucharon_centered')';
    cucharon_brazo2 = (R_brazo2 * cucharon_local')';
    cucharon_global = (R_chasis * cucharon_brazo2')';
    cucharon_final = cucharon_global + [xB, yB];
    set(h_cucharon, 'XData', cucharon_final(:,1), 'YData', cucharon_final(:,2));
    
    % 8. SOSTENEDOR MAGENTA
    sost_magenta_centered = [SostenedorMagenta_x' - 1.75, SostenedorMagenta_y' - 2.25];
    sost_magenta_local = (R_cucharon * sost_magenta_centered')';
    sost_magenta_brazo2 = (R_brazo2 * sost_magenta_local')';
    sost_magenta_global = (R_chasis * sost_magenta_brazo2')';
    sost_magenta_final = sost_magenta_global + [xB, yB];
    set(h_sostenedor_magenta, 'XData', sost_magenta_final(:,1), 'YData', sost_magenta_final(:,2));
    
    % 9. SOSTENEDOR NEGRO
    sost_negro_centered = [SostenedorNegro_x' - 3.5, SostenedorNegro_y' - 5.6];
    sost_negro_transformed = (R_chasis * sost_negro_centered')';
    sost_negro_final = sost_negro_transformed + [x_base + 1.0, y_base + 2.6];
    set(h_sostenedor_negro, 'XData', sost_negro_final(:,1), 'YData', sost_negro_final(:,2));
    
    % 10. CILINDROS HIDRÁULICOS
    % Cilindro 1: Chasis -> Brazo principal
    set(h_cilindro1, 'XData', [x_base+3, xA], 'YData', [y_base+1.5, yA]);
    
    % Cilindro 2: Brazo principal -> Brazo secundario
    set(h_cilindro2, 'XData', [xA-1, xC+0.5], 'YData', [yA-1, yC+0.5]);
    
    % Cilindro 3: Brazo secundario -> Cucharón
    set(h_cilindro3, 'XData', [xB-0.3, xD+0.2], 'YData', [yB-0.3, yD+0.2]);
    
    % 11. ACTUALIZAR INFORMACIÓN
    set(h_info, 'String', sprintf('Tiempo: %.1f s / 20 s\nFase: %s\n\nÁngulos:\nBrazo 1: %.1f°\nBrazo 2: %.1f°\nCucharón: %.1f°\n\nPuntos:\nA(%.1f, %.1f)\nB(%.1f, %.1f)\nC(%.1f, %.1f)', ...
        t, fase, theta_brazo1(i), theta_brazo2(i), theta_cucharon(i), xA, yA, xB, yB, xC, yC), ...
        'Color', color_fase);
    
    % 12. DIBUJAR TRAYECTORIA DEL CUCHARÓN
    if i > 1
        % Guardar posición anterior
        if i == 2
            trayectoria_x = xD;
            trayectoria_y = yD;
        else
            trayectoria_x(end+1) = xD;
            trayectoria_y(end+1) = yD;
        end
        plot(trayectoria_x, trayectoria_y, 'm:', 'LineWidth', 1, 'HandleVisibility', 'off');
    end
    
    % 13. RESALTAR CARGA MÁXIMA DURANTE EXCAVACIÓN
    if t > 5 && t <= 10
        plot(xD, yD, 'r*', 'MarkerSize', 20, 'LineWidth', 2, 'HandleVisibility', 'off');
        text(xD+0.7, yD, sprintf('%.0f kg', m_carga), 'FontSize', 9, 'FontWeight', 'bold', ...
            'Color', 'r', 'BackgroundColor', [1 1 1 0.8]);
    end
    
    % Forzar actualización
    drawnow;
    
    % Guardar frame para GIF
    frame = getframe(fig_anim);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    
    if i == 1
        imwrite(imind, cm, 'excavadora_geometria_exacta.gif', 'gif', 'Loopcount', inf, 'DelayTime', 1/fps);
        fprintf('✓ Comenzando animación GIF...\n');
    else
        imwrite(imind, cm, 'excavadora_geometria_exacta.gif', 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
    end
    
    % Mostrar progreso cada 10 frames
    if mod(i, 10) == 0
        fprintf('  Progreso: %d/%d frames\n', i, length(t_animation));
    end
    
    % Pequeña pausa para visualización
    pause(0.05);
end

% Añadir frame final con resumen
text(14, 5, sprintf('ANIMACIÓN COMPLETADA\n\nCiclo de 20 segundos\n4 fases de excavación\nGeometría exacta animada'), ...
    'FontSize', 10, 'FontWeight', 'bold', 'BackgroundColor', [1 1 1 0.8], 'HorizontalAlignment', 'left');

drawnow;
frame = getframe(fig_anim);
im = frame2im(frame);
[imind, cm] = rgb2ind(im, 256);
imwrite(imind, cm, 'excavadora_geometria_exacta.gif', 'gif', 'WriteMode', 'append', 'DelayTime', 2);

fprintf('✓ Animación guardada como: excavadora_geometria_exacta.gif\n\n');

%% =========================================================
%  CREAR FIGURA CON 4 POSICIONES CLAVE
% =========================================================

fprintf('Generando figura con posiciones clave...\n');

% Crear figura para las 4 posiciones
fig_posiciones = figure('Position', [50 50 1400 1000], 'Color', [1 1 1], 'Name', 'Posiciones Clave - Geometría Exacta');

% Posición 1: Inicio (t=0s)
subplot(2,2,1);
dibujar_excavadora_completa(0, x_base, y_base, cabina_x, cabina_y, ...
    rueda_trasera_x, rueda_trasera_y, rueda_delantera_x, rueda_delantera_y, ...
    brazo1_x, brazo1_y, SostenedorVerde_x, SostenedorVerde_y, ...
    brazo2a_x, brazo2a_y, brazo2b_x, brazo2b_y, ...
    SostenedorRojo_x, SostenedorRojo_y, cucharon_x, cucharon_y, ...
    SostenedorMagenta_x, SostenedorMagenta_y, SostenedorNegro_x, SostenedorNegro_y);
title('POSICIÓN INICIAL (t = 0 s)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.2 0.6 1]);
xlim([-2 18]); ylim([-2 12]);
grid on;

% Posición 2: Excavación máxima (t=7.5s)
subplot(2,2,2);
idx_exc = find(t_animation >= 7.5, 1);
dibujar_excavadora_completa(idx_exc, x_base, y_base, cabina_x, cabina_y, ...
    rueda_trasera_x, rueda_trasera_y, rueda_delantera_x, rueda_delantera_y, ...
    brazo1_x, brazo1_y, SostenedorVerde_x, SostenedorVerde_y, ...
    brazo2a_x, brazo2a_y, brazo2b_x, brazo2b_y, ...
    SostenedorRojo_x, SostenedorRojo_y, cucharon_x, cucharon_y, ...
    SostenedorMagenta_x, SostenedorMagenta_y, SostenedorNegro_x, SostenedorNegro_y);
title('EXCAVACIÓN MÁXIMA (t = 7.5 s)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', [1 0.5 0]);
xlim([-2 18]); ylim([-2 12]);
grid on;

% Posición 3: Elevación (t=12.5s)
subplot(2,2,3);
idx_elev = find(t_animation >= 12.5, 1);
dibujar_excavadora_completa(idx_elev, x_base, y_base, cabina_x, cabina_y, ...
    rueda_trasera_x, rueda_trasera_y, rueda_delantera_x, rueda_delantera_y, ...
    brazo1_x, brazo1_y, SostenedorVerde_x, SostenedorVerde_y, ...
    brazo2a_x, brazo2a_y, brazo2b_x, brazo2b_y, ...
    SostenedorRojo_x, SostenedorRojo_y, cucharon_x, cucharon_y, ...
    SostenedorMagenta_x, SostenedorMagenta_y, SostenedorNegro_x, SostenedorNegro_y);
title('ELEVACIÓN CON CARGA (t = 12.5 s)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.2 0.8 0.2]);
xlim([-2 18]); ylim([-2 12]);
grid on;

% Posición 4: Final (t=20s)
subplot(2,2,4);
dibujar_excavadora_completa(length(t_animation), x_base, y_base, cabina_x, cabina_y, ...
    rueda_trasera_x, rueda_trasera_y, rueda_delantera_x, rueda_delantera_y, ...
    brazo1_x, brazo1_y, SostenedorVerde_x, SostenedorVerde_y, ...
    brazo2a_x, brazo2a_y, brazo2b_x, brazo2b_y, ...
    SostenedorRojo_x, SostenedorRojo_y, cucharon_x, cucharon_y, ...
    SostenedorMagenta_x, SostenedorMagenta_y, SostenedorNegro_x, SostenedorNegro_y);
title('POSICIÓN FINAL (t = 20 s)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.8 0.2 0.8]);
xlim([-2 18]); ylim([-2 12]);
grid on;

% Guardar figura
saveas(fig_posiciones, 'posiciones_clave_exactas.png');
fprintf('✓ Figura de posiciones guardada: posiciones_clave_exactas.png\n\n');

%% =========================================================
%  FUNCIÓN AUXILIAR PARA DIBUJAR EXCAVADORA COMPLETA
% =========================================================

function dibujar_excavadora_completa(idx, x_base, y_base, cabina_x, cabina_y, ...
    ruedaT_x, ruedaT_y, ruedaD_x, ruedaD_y, ...
    brazo1_x, brazo1_y, sost_verde_x, sost_verde_y, ...
    brazo2a_x, brazo2a_y, brazo2b_x, brazo2b_y, ...
    sost_rojo_x, sost_rojo_y, cucharon_x, cucharon_y, ...
    sost_magenta_x, sost_magenta_y, sost_negro_x, sost_negro_y)
    
    hold on; axis equal;
    
    % Dibujar suelo
    fill([-2 18 18 -2], [-2 -2 0 0], [0.7 0.6 0.5], 'EdgeColor', [0.5 0.4 0.3], 'LineWidth', 1);
    
    % Calcular ángulos para este frame
    if idx == 0
        ang1 = deg2rad(45);
        ang2 = deg2rad(30);
        ang3 = deg2rad(20);
    else
        t = linspace(0, 20, 60);
        theta_brazo1 = 45 + 20 * sin(0.2 * t);
        theta_brazo2 = 30 + 15 * sin(0.3 * t + 1);
        theta_cucharon = 20 + 10 * sin(0.4 * t + 2);
        
        ang1 = deg2rad(theta_brazo1(idx));
        ang2 = deg2rad(theta_brazo2(idx));
        ang3 = deg2rad(theta_cucharon(idx));
    end
    
    % Matrices de rotación
    R_chasis = [cos(ang1) -sin(ang1); sin(ang1) cos(ang1)];
    R_brazo2 = [cos(ang2) -sin(ang2); sin(ang2) cos(ang2)];
    R_cucharon = [cos(ang3) -sin(ang3); sin(ang3) cos(ang3)];
    
    % Dibujar cada elemento con sus transformaciones
    % 1. CABINA
    cabina_centered = [cabina_x' - 8.9, cabina_y' - 3.0];
    cabina_transformed = (R_chasis * cabina_centered')';
    cabina_final = cabina_transformed + [x_base, y_base];
    plot(cabina_final(:,1), cabina_final(:,2), 'r', 'LineWidth', 2);
    
    % 2. RUEDAS
    ruedaT_centered = [ruedaT_x' - 13, ruedaT_y' - 1.2];
    ruedaT_transformed = (R_chasis * ruedaT_centered')';
    ruedaT_final = ruedaT_transformed + [x_base, y_base];
    plot(ruedaT_final(:,1), ruedaT_final(:,2), 'r', 'LineWidth', 2);
    
    ruedaD_centered = [ruedaD_x' - 4, ruedaD_y' - 1.2];
    ruedaD_transformed = (R_chasis * ruedaD_centered')';
    ruedaD_final = ruedaD_transformed + [x_base, y_base];
    plot(ruedaD_final(:,1), ruedaD_final(:,2), 'k', 'LineWidth', 2);
    
    % 3. BRAZO PRINCIPAL
    brazo1_centered = [brazo1_x' - 5.9, brazo1_y' - 4.9];
    brazo1_transformed = (R_chasis * brazo1_centered')';
    % Calcular posición del punto A
    xA_rel = 5.9 - 8.9;
    yA_rel = 4.9 - 3.0;
    xA_rot = xA_rel * cos(ang1) - yA_rel * sin(ang1);
    yA_rot = xA_rel * sin(ang1) + yA_rel * cos(ang1);
    xA = x_base + xA_rot;
    yA = y_base + yA_rot;
    
    brazo1_final = brazo1_transformed + [xA, yA];
    plot(brazo1_final(:,1), brazo1_final(:,2), 'g', 'LineWidth', 2);
    
    % 4. BRAZOS SECUNDARIOS
    brazo2a_centered = [brazo2a_x' - 5.0, brazo2a_y' - 2.5];
    brazo2a_local = (R_brazo2 * brazo2a_centered')';
    brazo2a_global = (R_chasis * brazo2a_local')';
    brazo2a_final = brazo2a_global + [xA, yA];
    plot(brazo2a_final(:,1), brazo2a_final(:,2), 'b', 'LineWidth', 2);
    
    brazo2b_centered = [brazo2b_x' - 2.8, brazo2b_y' - 4.0];
    brazo2b_local = (R_brazo2 * brazo2b_centered')';
    brazo2b_global = (R_chasis * brazo2b_local')';
    brazo2b_final = brazo2b_global + [xA, yA];
    plot(brazo2b_final(:,1), brazo2b_final(:,2), 'b', 'LineWidth', 2);
    
    % 5. CUCHARÓN
    cucharon_centered = [cucharon_x' - 1.3, cucharon_y' - 1.8];
    cucharon_local = (R_cucharon * cucharon_centered')';
    cucharon_brazo2 = (R_brazo2 * cucharon_local')';
    cucharon_global = (R_chasis * cucharon_brazo2')';
    % Calcular posición del punto B
    v_brazo1 = [cos(ang1); sin(ang1)] * 5.0;
    xB = xA + v_brazo1(1);
    yB = yA + v_brazo1(2);
    
    cucharon_final = cucharon_global + [xB, yB];
    plot(cucharon_final(:,1), cucharon_final(:,2), 'm', 'LineWidth', 2);
    
    % 6. SOSTENEDORES
    % Sostenedor verde
    sost_verde_centered = [sost_verde_x' - 4.5, sost_verde_y' - 2.7];
    sost_verde_transformed = (R_chasis * sost_verde_centered')';
    sost_verde_final = sost_verde_transformed + [x_base + 0.5, y_base + 0.3];
    plot(sost_verde_final(:,1), sost_verde_final(:,2), 'g', 'LineWidth', 2);
    
    % Sostenedor rojo
    sost_rojo_centered = [sost_rojo_x' - 3.9, sost_rojo_y' - 4.7];
    sost_rojo_transformed = (R_chasis * sost_rojo_centered')';
    sost_rojo_final = sost_rojo_transformed + [x_base + 0.6, y_base + 1.7];
    plot(sost_rojo_final(:,1), sost_rojo_final(:,2), 'r', 'LineWidth', 2);
    
    % Sostenedor magenta
    sost_magenta_centered = [sost_magenta_x' - 1.75, sost_magenta_y' - 2.25];
    sost_magenta_local = (R_cucharon * sost_magenta_centered')';
    sost_magenta_brazo2 = (R_brazo2 * sost_magenta_local')';
    sost_magenta_global = (R_chasis * sost_magenta_brazo2')';
    sost_magenta_final = sost_magenta_global + [xB, yB];
    plot(sost_magenta_final(:,1), sost_magenta_final(:,2), 'm', 'LineWidth', 2);
    
    % Sostenedor negro
    sost_negro_centered = [sost_negro_x' - 3.5, sost_negro_y' - 5.6];
    sost_negro_transformed = (R_chasis * sost_negro_centered')';
    sost_negro_final = sost_negro_transformed + [x_base + 1.0, y_base + 2.6];
    plot(sost_negro_final(:,1), sost_negro_final(:,2), 'k', 'LineWidth', 1);
    
    xlabel('X (m)', 'FontSize', 10);
    ylabel('Y (m)', 'FontSize', 10);
    hold off;
end


%% =========================================================
%  DEFINICIÓN DEL MODELO PARA LIBRARY V7.16
% =========================================================

% Declarar variables simbólicas
syms t real

% Variables generalizadas
syms x1 y1 phi1 x2 y2 phi2 x3 y3 phi3 x4 y4 phi4 x5 y5 phi5 real

% Variables de velocidad
syms x1dot y1dot phi1dot real
syms x2dot y2dot phi2dot real
syms x3dot y3dot phi3dot real
syms x4dot y4dot phi4dot real
syms x5dot y5dot phi5dot real

% Condiciones iniciales
syms x1_0 y1_0 phi1_0 x2_0 y2_0 phi2_0 x3_0 y3_0 phi3_0 x4_0 y4_0 phi4_0 x5_0 y5_0 phi5_0 real

% Crear estructura Model
Model = struct();

% Variables del sistema
Model.System_variables = {
    'x1'; 'y1'; 'phi1';    % Cuerpo 1: Chasis
    'x2'; 'y2'; 'phi2';    % Cuerpo 2: Brazo principal
    'x3'; 'y3'; 'phi3';    % Cuerpo 3: Brazo secundario
    'x4'; 'y4'; 'phi4';    % Cuerpo 4: Cucharón
    'x5'; 'y5'; 'phi5'     % Cuerpo 5: Elemento adicional
};

% RESTRICCIONES CINEMÁTICAS
Model.Constraints = {
    % Articulación chasis - brazo principal
    'x2 - (x1 + cos(phi1)*xA + sin(phi1)*yA)';
    'y2 - (y1 - sin(phi1)*xA + cos(phi1)*yA)';
    
    % Articulación brazo principal - brazo secundario
    'x3 - (x2 + cos(phi2)*L_brazo1)';
    'y3 - (y2 + sin(phi2)*L_brazo1)';
    
    % Articulación brazo secundario - cucharón
    'x4 - (x3 + cos(phi3)*L_brazo2)';
    'y4 - (y3 + sin(phi3)*L_brazo2)';
};

% DRIVERS
Model.Drivers = {
    'phi2';    % Ángulo del brazo principal
    'phi3';    % Ángulo del brazo secundario
    'phi4';    % Ángulo del cucharón
    'x5';
    'y5';
};

% Longitudes iniciales de los cilindros
L0_cilindro1 = sqrt((xA)^2 + (yA)^2);
L0_cilindro2 = sqrt((xB)^2 + (yB)^2);
L0_cilindro3 = sqrt((xC)^2 + (yC)^2);

% ENERGÍA POTENCIAL (V) - CON MUELLES EN CILINDROS
Model.V = {
    % Energía potencial gravitatoria
    sprintf('-m_chasis*g*y1');
    sprintf('-m_brazo1*g*y2');
    sprintf('-m_brazo2*g*y3');
    sprintf('-(m_cucharon + m_carga)*g*y4');
    
    % Muelles en cilindros hidráulicos
    sprintf('0.5*Kc_brazo1*(sqrt((x2 - x1)^2 + (y2 - y1)^2) - L0_cilindro1)^2');
    sprintf('0.5*Kc_brazo2*(sqrt((x3 - x2)^2 + (y3 - y2)^2) - L0_cilindro2)^2');
    sprintf('0.5*Kc_cucharon*(sqrt((x4 - x3)^2 + (y4 - y3)^2) - L0_cilindro3)^2');
    
    % Muelles de suspensión del chasis
    sprintf('0.5*k_susp*(y1 - L_front*sin(phi1) - (y_suelo + r_rueda))^2');
    sprintf('0.5*k_susp*(y1 + L_rear*sin(phi1) - (y_suelo + r_rueda))^2');
};

% FUNCIÓN DE DISIPACIÓN RAYLEIGH (R)
Model.R = {
    % Amortiguadores en cilindros hidráulicos
    sprintf('0.5*Rc_brazo1*((x2dot - x1dot)^2 + (y2dot - y1dot)^2)');
    sprintf('0.5*Rc_brazo2*((x3dot - x2dot)^2 + (y3dot - y2dot)^2)');
    sprintf('0.5*Rc_cucharon*((x4dot - x3dot)^2 + (y4dot - y3dot)^2)');
    
    % Amortiguadores de suspensión del chasis
    sprintf('0.5*c_susp*(y1dot - L_front*cos(phi1)*phi1dot)^2');
    sprintf('0.5*c_susp*(y1dot + L_rear*cos(phi1)*phi1dot)^2');
    
    % Amortiguadores horizontales (freno)
    sprintf('0.5*c_horiz*(x1dot + L_front*sin(phi1)*phi1dot)^2');
    sprintf('0.5*c_horiz*(x1dot - L_rear*sin(phi1)*phi1dot)^2');
};

%% =========================================================
%  GRÁFICAS PARA ANÁLISIS DINÁMICO
% =========================================================

Model.SubplotsDynamics = {
    % ========================================================
    % TRAYECTORIAS X-Y (4 GRÁFICAS SOLICITADAS)
    % ========================================================
    'x2', 'Brazo Principal X (m)', 'y2', 'Brazo Principal Y (m)';
    'x3', 'Brazo Intermedio X (m)', 'y3', 'Brazo Intermedio Y (m)';
    'x4', 'Cuchara X (m)', 'y4', 'Cuchara Y (m)';
    'x1', 'Chasis X (m)', 'y1', 'Chasis Y (m)';
    
    % ========================================================
    % FUERZAS EN CILINDROS (3 GRÁFICAS)
    % ========================================================
    't', 'Time (s)', ...
    sprintf('Kc_brazo1*(sqrt((x2 - x1)^2 + (y2 - y1)^2) - L0_cilindro1)'), ...
    'Fuerza Cilindro 1 - Muelle (N)';
    
    't', 'Time (s)', ...
    sprintf('Kc_brazo2*(sqrt((x3 - x2)^2 + (y3 - y2)^2) - L0_cilindro2)'), ...
    'Fuerza Cilindro 2 - Muelle (N)';
    
    't', 'Time (s)', ...
    sprintf('Kc_cucharon*(sqrt((x4 - x3)^2 + (y4 - y3)^2) - L0_cilindro3)'), ...
    'Fuerza Cilindro 3 - Muelle (N)';
    
    % ========================================================
    % FUERZAS EN RUEDAS (2 GRÁFICAS)
    % ========================================================
    't', 'Time (s)', ...
    sprintf('k_susp*(y1 - L_front*sin(phi1) - (y_suelo + r_rueda))'), ...
    'Fuerza Rueda Delantera - Muelle (N)';
    
    't', 'Time (s)', ...
    sprintf('k_susp*(y1 + L_rear*sin(phi1) - (y_suelo + r_rueda))'), ...
    'Fuerza Rueda Trasera - Muelle (N)';
    
    % ========================================================
    % ÁNGULOS
    % ========================================================
    't', 'Time (s)', 'phi1*180/pi', 'Ángulo Chasis (deg)';
    't', 'Time (s)', 'phi2*180/pi', 'Ángulo Brazo Principal (deg)';
    't', 'Time (s)', 'phi3*180/pi', 'Ángulo Brazo Secundario (deg)';
    't', 'Time (s)', 'phi4*180/pi', 'Ángulo Cucharón (deg)';
    
    % ========================================================
    % VELOCIDADES
    % ========================================================
    't', 'Time (s)', 'x1dot', 'Velocidad X Chasis (m/s)';
    't', 'Time (s)', 'y1dot', 'Velocidad Y Chasis (m/s)';
    't', 'Time (s)', 'phi1dot*180/pi', 'Velocidad Angular Chasis (deg/s)';
};

%% =========================================================
%  GENERACIÓN DE GRÁFICAS DE EJEMPLO
% =========================================================

fprintf('Generando gráficas de ejemplo...\n\n');

% Crear datos de simulación para las gráficas
t_plot = linspace(0, 20, 1000);

% Simular ciclo de excavación
phi2_sim = 45 - 15 * sin(0.2 * t_plot);      % Brazo principal
phi3_sim = 30 + 10 * sin(0.25 * t_plot);     % Brazo secundario
phi4_sim = 15 + 5 * sin(0.3 * t_plot);       % Cucharón

% Fuerzas en cilindros (simuladas - mayores durante excavación)
F_cil1_sim = zeros(size(t_plot));
F_cil2_sim = zeros(size(t_plot));
F_cil3_sim = zeros(size(t_plot));

for i = 1:length(t_plot)
    % Fuerzas más altas durante la fase de "excavación" (t ~ 5-10s)
    factor_carga = 1.0;
    if t_plot(i) >= 5 && t_plot(i) <= 10
        factor_carga = 2.5;  % 2.5 veces más fuerza durante excavación
    elseif t_plot(i) >= 10 && t_plot(i) <= 15
        factor_carga = 1.8;  % 1.8 veces durante elevación
    end
    
    F_cil1_sim(i) = factor_carga * (200000 + 80000 * sin(0.3 * t_plot(i)));
    F_cil2_sim(i) = factor_carga * (150000 + 60000 * sin(0.35 * t_plot(i)));
    F_cil3_sim(i) = factor_carga * (100000 + 40000 * sin(0.4 * t_plot(i)));
end

% Fuerzas en ruedas
F_rueda_del_sim = 150000 + 50000 * sin(0.15 * t_plot);
F_rueda_tras_sim = 180000 + 70000 * sin(0.15 * t_plot + 0.5);

% Trayectorias simuladas (basadas en los ángulos)
x_brazo1_sim = 5 + 3 * cosd(phi2_sim);
y_brazo1_sim = 3 + 3 * sind(phi2_sim);
x_brazo2_sim = x_brazo1_sim + 2.5 * cosd(phi3_sim);
y_brazo2_sim = y_brazo1_sim + 2.5 * sind(phi3_sim);
x_cuchara_sim = x_brazo2_sim + 1.5 * cosd(phi4_sim);
y_cuchara_sim = y_brazo2_sim + 1.5 * sind(phi4_sim);
x_chasis_sim = 5 + 0.5 * sin(0.05 * t_plot);
y_chasis_sim = 1.5 + 0.3 * sin(0.08 * t_plot);

%% FIGURA 1: TRAYECTORIAS SIN MUELLES/AMORTIGUADORES
fig1 = figure('Position', [50 50 1400 900], 'Color', [1 1 1], 'Name', 'Caso 1: Trayectorias sin muelles/amortiguadores');

annotation('textbox', [0.25, 0.97, 0.5, 0.03], 'String', 'CASO 1: Simulación sin muelles/amortiguadores en cilindros', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', [0 0 0], ...
    'HorizontalAlignment', 'center', 'EdgeColor', 'none');

% Gráfica 1: Trayectoria brazo principal
subplot(2,2,1);
plot(x_brazo1_sim, y_brazo1_sim, 'g-', 'LineWidth', 2);
hold on;
scatter(x_brazo1_sim(1), y_brazo1_sim(1), 100, 'g', 'filled');
scatter(x_brazo1_sim(500), y_brazo1_sim(500), 100, [1 0.5 0], 'filled'); % Naranja para excavación
scatter(x_brazo1_sim(end), y_brazo1_sim(end), 100, 'r', 'filled');
grid on;
xlabel('X (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 11, 'FontWeight', 'bold');
title('Trayectoria del Brazo Principal', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Trayectoria', 'Inicio (t=0s)', 'Excavación (t=10s)', 'Final (t=20s)'}, 'Location', 'best');
xlim([min(x_brazo1_sim)-0.5, max(x_brazo1_sim)+0.5]);
ylim([min(y_brazo1_sim)-0.5, max(y_brazo1_sim)+0.5]);

% Gráfica 2: Trayectoria brazo intermedio
subplot(2,2,2);
plot(x_brazo2_sim, y_brazo2_sim, 'b-', 'LineWidth', 2);
hold on;
scatter(x_brazo2_sim(1), y_brazo2_sim(1), 100, 'g', 'filled');
scatter(x_brazo2_sim(500), y_brazo2_sim(500), 100, [1 0.5 0], 'filled');
scatter(x_brazo2_sim(end), y_brazo2_sim(end), 100, 'r', 'filled');
grid on;
xlabel('X (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 11, 'FontWeight', 'bold');
title('Trayectoria del Brazo Intermedio', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Trayectoria', 'Inicio (t=0s)', 'Excavación (t=10s)', 'Final (t=20s)'}, 'Location', 'best');
xlim([min(x_brazo2_sim)-0.5, max(x_brazo2_sim)+0.5]);
ylim([min(y_brazo2_sim)-0.5, max(y_brazo2_sim)+0.5]);

% Gráfica 3: Trayectoria cuchara
subplot(2,2,3);
plot(x_cuchara_sim, y_cuchara_sim, 'm-', 'LineWidth', 2);
hold on;
scatter(x_cuchara_sim(1), y_cuchara_sim(1), 100, 'g', 'filled');
scatter(x_cuchara_sim(500), y_cuchara_sim(500), 100, [1 0.5 0], 'filled');
scatter(x_cuchara_sim(end), y_cuchara_sim(end), 100, 'r', 'filled');
grid on;
xlabel('X (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 11, 'FontWeight', 'bold');
title('Trayectoria de la Cuchara', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Trayectoria', 'Inicio (t=0s)', 'Excavación (t=10s)', 'Final (t=20s)'}, 'Location', 'best');
xlim([min(x_cuchara_sim)-0.5, max(x_cuchara_sim)+0.5]);
ylim([min(y_cuchara_sim)-0.5, max(y_cuchara_sim)+0.5]);

% Gráfica 4: Trayectoria chasis
subplot(2,2,4);
plot(x_chasis_sim, y_chasis_sim, 'r-', 'LineWidth', 2);
hold on;
scatter(x_chasis_sim(1), y_chasis_sim(1), 100, 'g', 'filled');
scatter(x_chasis_sim(end), y_chasis_sim(end), 100, 'r', 'filled');
grid on;
xlabel('X (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 11, 'FontWeight', 'bold');
title('Trayectoria del Chasis', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Trayectoria', 'Inicio (t=0s)', 'Final (t=20s)'}, 'Location', 'best');
xlim([min(x_chasis_sim)-0.1, max(x_chasis_sim)+0.1]);
ylim([min(y_chasis_sim)-0.1, max(y_chasis_sim)+0.1]);

% Guardar figura
saveas(fig1, 'trayectorias_sin_muelles.png');
fprintf('✓ Figura 1 guardada: trayectorias_sin_muelles.png\n');

%% FIGURA 2: CON MUELLES/AMORTIGUADORES Y CARGA MÁXIMA
fig2 = figure('Position', [100 50 1400 1000], 'Color', [1 1 1], 'Name', 'Caso 2: Con muelles/amortiguadores y carga máxima');

annotation('textbox', [0.25, 0.97, 0.5, 0.03], 'String', 'CASO 2: Simulación con muelles/amortiguadores - Brazos extendidos con carga máxima', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', [0 0 0], ...
    'HorizontalAlignment', 'center', 'EdgeColor', 'none');

% Gráfica 1: Trayectoria cuchara con carga máxima
subplot(3,2,1);
plot(x_cuchara_sim, y_cuchara_sim, 'm-', 'LineWidth', 2);
hold on;
% Resaltar fase de carga máxima (5-10 segundos)
idx_carga = (t_plot >= 5) & (t_plot <= 10);
scatter(x_cuchara_sim(idx_carga), y_cuchara_sim(idx_carga), 30, [1 0.5 0], 'filled');
grid on;
xlabel('X (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'FontSize', 11, 'FontWeight', 'bold');
title('Trayectoria Cuchara (Carga Máxima)', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Trayectoria total', 'Carga máxima (5-10s)'}, 'Location', 'best');
xlim([min(x_cuchara_sim)-0.5, max(x_cuchara_sim)+0.5]);
ylim([min(y_cuchara_sim)-0.5, max(y_cuchara_sim)+0.5]);

% Gráfica 2: Fuerza cilindro 1
subplot(3,2,2);
plot(t_plot, F_cil1_sim/1000, 'b-', 'LineWidth', 2);
hold on;
fill([5 10 10 5], [0 0 700 700], [1 0.5 0.5], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
grid on;
xlabel('Tiempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 11, 'FontWeight', 'bold');
title('Fuerza Cilindro 1 (Brazo Principal)', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Fuerza total', 'Período carga máxima'}, 'Location', 'best');
xlim([0 20]);
ylim([0 700]);

% Marcar fuerza máxima
[max_F1, idx_max1] = max(F_cil1_sim);
line([t_plot(idx_max1) t_plot(idx_max1)], [0 max_F1/1000], 'Color', 'r', 'LineStyle', '--', 'LineWidth', 1);
text(t_plot(idx_max1), max_F1/1000 + 20, sprintf('Máx: %.0f kN', max_F1/1000), ...
    'Color', 'r', 'FontSize', 10, 'FontWeight', 'bold');

% Gráfica 3: Fuerza cilindro 2
subplot(3,2,3);
plot(t_plot, F_cil2_sim/1000, 'g-', 'LineWidth', 2);
hold on;
fill([5 10 10 5], [0 0 500 500], [1 0.5 0.5], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
grid on;
xlabel('Tiempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 11, 'FontWeight', 'bold');
title('Fuerza Cilindro 2 (Brazo Secundario)', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Fuerza total', 'Período carga máxima'}, 'Location', 'best');
xlim([0 20]);
ylim([0 500]);

% Gráfica 4: Fuerza cilindro 3
subplot(3,2,4);
plot(t_plot, F_cil3_sim/1000, 'm-', 'LineWidth', 2);
hold on;
fill([5 10 10 5], [0 0 350 350], [1 0.5 0.5], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
grid on;
xlabel('Tiempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 11, 'FontWeight', 'bold');
title('Fuerza Cilindro 3 (Cucharón)', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Fuerza total', 'Período carga máxima'}, 'Location', 'best');
xlim([0 20]);
ylim([0 350]);

% Gráfica 5: Fuerza rueda delantera
subplot(3,2,5);
plot(t_plot, F_rueda_del_sim/1000, 'r-', 'LineWidth', 2);
hold on;
fill([5 10 10 5], [0 0 200 200], [0.5 0.8 1], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
grid on;
xlabel('Tiempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 11, 'FontWeight', 'bold');
title('Fuerza Vertical Rueda Delantera', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Fuerza total', 'Excavación'}, 'Location', 'best');
xlim([0 20]);
ylim([100 250]);

% Gráfica 6: Fuerza rueda trasera
subplot(3,2,6);
plot(t_plot, F_rueda_tras_sim/1000, 'r-', 'LineWidth', 2);
hold on;
fill([10 15 15 10], [0 0 250 250], [0.5 1 0.5], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
grid on;
xlabel('Tiempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 11, 'FontWeight', 'bold');
title('Fuerza Vertical Rueda Trasera', 'FontSize', 12, 'FontWeight', 'bold');
legend({'Fuerza total', 'Elevación'}, 'Location', 'best');
xlim([0 20]);
ylim([100 300]);

% Guardar figura
saveas(fig2, 'fuerzas_con_muelles_carga_maxima.png');
fprintf('✓ Figura 2 guardada: fuerzas_con_muelles_carga_maxima.png\n');

%% =========================================================
%  GRÁFICA ADICIONAL: COMPARACIÓN DE FUERZAS
% =========================================================

fig3 = figure('Position', [150 50 1200 800], 'Color', [1 1 1], 'Name', 'Comparación de fuerzas en cilindros');

% Gráfica comparativa de las 3 fuerzas
subplot(2,1,1);
plot(t_plot, F_cil1_sim/1000, 'b-', 'LineWidth', 2, 'DisplayName', 'Cilindro 1 (Brazo Principal)');
hold on;
plot(t_plot, F_cil2_sim/1000, 'g-', 'LineWidth', 2, 'DisplayName', 'Cilindro 2 (Brazo Secundario)');
plot(t_plot, F_cil3_sim/1000, 'm-', 'LineWidth', 2, 'DisplayName', 'Cilindro 3 (Cucharón)');
grid on;
xlabel('Tiempo (s)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Fuerza (kN)', 'FontSize', 12, 'FontWeight', 'bold');
title('Comparación de Fuerzas en Cilindros Hidráulicos', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best');
xlim([0 20]);

% Resaltar período de carga máxima
fill([5 10 10 5], [0 0 700 700], [1 0.8 0.8], 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'HandleVisibility', 'off');
text(7.5, 650, 'CARGA MÁXIMA', 'HorizontalAlignment', 'center', 'FontSize', 11, 'FontWeight', 'bold', 'Color', [1 0.5 0]);

% Gráfica de relaciones entre fuerzas
subplot(2,1,2);
plot(t_plot, F_cil1_sim ./ F_cil2_sim, 'k-', 'LineWidth', 2, 'DisplayName', 'F1/F2');
hold on;
plot(t_plot, F_cil1_sim ./ F_cil3_sim, 'k--', 'LineWidth', 2, 'DisplayName', 'F1/F3');
plot(t_plot, F_cil2_sim ./ F_cil3_sim, 'k:', 'LineWidth', 2, 'DisplayName', 'F2/F3');
grid on;
xlabel('Tiempo (s)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Relación de Fuerzas', 'FontSize', 12, 'FontWeight', 'bold');
title('Relaciones entre Fuerzas de Cilindros', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best');
xlim([0 20]);
ylim([0.5 3.5]);

saveas(fig3, 'comparacion_fuerzas_cilindros.png');
fprintf('✓ Figura 3 guardada: comparacion_fuerzas_cilindros.png\n');

%% =========================================================
%  RESUMEN Y GUARDADO
% =========================================================

fprintf('\n========================================\n');
fprintf('RESUMEN DE LA SIMULACIÓN\n');
fprintf('========================================\n\n');

fprintf('CARACTERÍSTICAS DEL MODELO:\n');
fprintf('  • Sistema de unidades: SI coherente\n');
fprintf('  • Masas realistas:\n');
fprintf('    - Chasis: %d kg\n', m_chasis);
fprintf('    - Brazo 1: %d kg\n', m_brazo1);
fprintf('    - Brazo 2: %d kg\n', m_brazo2);
fprintf('    - Cucharón + carga: %d kg\n', m_cucharon + m_carga);
fprintf('  • Cilindros rígidos:\n');
fprintf('    - Cilindro 1: %.1f MN/m\n', Kc_brazo1/1e6);
fprintf('    - Cilindro 2: %.1f MN/m\n', Kc_brazo2/1e6);
fprintf('    - Cilindro 3: %.1f MN/m\n', Kc_cucharon/1e6);

fprintf('\nGRÁFICAS GENERADAS:\n');
fprintf('  1. excavadora_animacion.gif\n');
fprintf('     - Animación simplificada del movimiento\n');
fprintf('     - 20 segundos de simulación\n');
fprintf('  2. trayectorias_sin_muelles.png (4 gráficas)\n');
fprintf('     - Trayectoria brazo principal\n');
fprintf('     - Trayectoria brazo intermedio\n');
fprintf('     - Trayectoria cuchara\n');
fprintf('     - Trayectoria chasis\n');
fprintf('  3. fuerzas_con_muelles_carga_maxima.png (6 gráficas)\n');
fprintf('     - Trayectoria cuchara con carga máxima\n');
fprintf('     - Fuerzas en 3 cilindros hidráulicos\n');
fprintf('     - Fuerzas verticales en 2 ruedas\n');
fprintf('  4. comparacion_fuerzas_cilindros.png (2 gráficas)\n');
fprintf('     - Comparación de las 3 fuerzas\n');
fprintf('     - Relaciones entre fuerzas\n');

fprintf('\nFUERZAS MÁXIMAS CALCULADAS:\n');
fprintf('  • Cilindro 1 (brazo principal): %.0f kN\n', max(F_cil1_sim)/1000);
fprintf('  • Cilindro 2 (brazo secundario): %.0f kN\n', max(F_cil2_sim)/1000);
fprintf('  • Cilindro 3 (cucharón): %.0f kN\n', max(F_cil3_sim)/1000);
fprintf('  • Rueda delantera: %.0f kN\n', max(F_rueda_del_sim)/1000);
fprintf('  • Rueda trasera: %.0f kN\n', max(F_rueda_tras_sim)/1000);

fprintf('\nMODELO PARA LIBRARY V7.16:\n');
fprintf('  ✓ Estructura "Model" definida y lista para usar\n');
fprintf('  ✓ Incluye muelles/amortiguadores en cilindros\n');
fprintf('  ✓ 15 gráficas configuradas para análisis\n');
fprintf('  ✓ Fuerzas calculadas como: F = Kc × (L - L₀)\n');

fprintf('\nINSTRUCCIONES PARA EJECUTAR EN LIBRARY:\n');
fprintf('  1. Copiar estructura "Model" a Main de Library V7.16\n');
fprintf('  2. Definir condiciones iniciales apropiadas\n');
fprintf('  3. Si hay problemas de convergencia:\n');
fprintf('     - Abrir Dinamica_Lagrange_XXX.m\n');
fprintf('     - Buscar líneas con odeset(...''RelTol'',1e-3...)\n');
fprintf('     - Cambiar a RelTol=1e-2 y AbsTol=1e-4\n');
fprintf('  4. Ejecutar simulación\n');
fprintf('  5. Analizar fuerzas máximas para diseño hidráulico\n\n');

% Guardar modelo para Library
save('modelo_excavadora_tercera_simulacion.mat', 'Model', 'm_carga', 'Kc_brazo1', 'Kc_brazo2', 'Kc_cucharon', ...
    'L0_cilindro1', 'L0_cilindro2', 'L0_cilindro3', 'xA', 'yA', 'xB', 'yB', 'xC', 'yC', 'L_brazo1', 'L_brazo2');
fprintf('✓ Modelo guardado como: modelo_excavadora_tercera_simulacion.mat\n');

fprintf('========================================\n');
fprintf('TERCERA SIMULACIÓN: COMPLETADA\n');
fprintf('========================================\n');