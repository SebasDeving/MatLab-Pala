% Primera Fase: Chasis Fijo
% Definición de restricciones para fijar el chasis como cuerpo fijo

% Restricciones cinemáticas para fijar el chasis (cuerpo 1)
Model.Constraints = {
    'x1 - x10';   % Fija x del cuerpo 1
    'y1 - y10';   % Fija y del cuerpo 1
    'phi1 - phi10' % Fija ángulo del cuerpo 1
};

% Ecuaciones motrices (drivers) solo para t=0
Model.Drivers = {
    'phi2 - phi20 + 2*pi*t'; 
    'phi5'
};

% Definición de desplazamientos generalizados
Model.System_variables = {'x1'; 'y1'; 'phi1'; 'x2'; 'y2'; 'phi2'; 
                          'x3'; 'y3'; 'phi3'; 'x4'; 'y4'; 'phi4';
                          'x5'; 'y5'; 'phi5'};

% Generar variables de velocidad (añade 'dot' al final de cada variable)
Velocidades = cellfun(@(v) [v 'dot'], Model.System_variables, 'UniformOutput', false);

% Generar variables de posición inicial (añade '_0' al final de cada variable)
Q0 = cellfun(@(v) [v '_0'], Model.System_variables, 'UniformOutput', false);

% Mostrar resultados (opcional)
disp('Velocidades:');
disp(strjoin(Velocidades, ' '));
disp('Q0:');
disp(strjoin(Q0, ' '));

% Nota: Asegúrate de definir x10, y10, phi10 como los valores iniciales deseados para el chasis.

figure; hold on; axis equal; grid on;
title('Pala Excavadora - Esquema 2D');
xlabel('X'); ylabel('Y');

% --- Cabina y chasis (rojo) ---
cabina_x = [4 3.5 3.5 3.0 3.0 5 5 6 6.5 9 9.5 13.8 13.8 12.5 10 10 5 4];
cabina_y = [2 1.7 1.5 1.5 2.1 4.5 5 5 7 7 5.5 5.2 2.3 1.8 1.8 1.3 1.3 2];
plot(cabina_x, cabina_y, 'r', 'LineWidth', 2); % Dibuja la cabina y chasis

% --- Rueda trasera (rojo) ---
theta = linspace(0,2*pi,100);
rueda_trasera_x = 13 + 1.4*cos(theta); % Centro en (9,1.2), radio 1.2
rueda_trasera_y = 1.2 + 1.4*sin(theta);
plot(rueda_trasera_x, rueda_trasera_y, 'r', 'LineWidth', 2); % Rueda trasera

% --- Rueda delantera (negro) ---
rueda_delantera_x = 4 + 1.4*cos(theta); % Centro en (4,1.2), radio 1.2
rueda_delantera_y = 1.2 + 1.4*sin(theta);
plot(rueda_delantera_x, rueda_delantera_y, 'k', 'LineWidth', 2); % Rueda delantera

% --- Brazo principal (verde) ---
brazo1_x = [5.9 4.5 3.5 3 2.5 2 2 2.3 2.3 2 1.5 1 1 1.3 3.5 4.6 4.7 4.7 5.9 5.9];
brazo1_y = [4.9 4.9 4 4.5 4 4 3.6 3.6 3.1 2.6 2 1.6 1.2 1.2 3.2 4 4 4.4 4.4 4.9];
plot(brazo1_x, brazo1_y, 'g', 'LineWidth', 2); % Brazo principal

% --- Brazo principal (verde) ---
SostenedorVerde_x = [4 5 5.1 4.2 4];
SostenedorVerde_y = [2.4 3.4 3.1 2.1 2.4];
plot(SostenedorVerde_x, SostenedorVerde_y, 'g', 'LineWidth', 2); % Sostenedor Verde

% --- Brazo secundario (azul) ---
brazo2_x = [4 5.7 6 4.4];
brazo2_y = [1.6 3.4 3 1.4];
plot(brazo2_x, brazo2_y, 'b', 'LineWidth', 2); % Brazo secundario

% --- Brazo Primario (azul) ---
brazo2_x = [1.6 1.5 2 3.8 4 1.6];
brazo2_y = [2 2.1 4 6 5.7 2];
plot(brazo2_x, brazo2_y, 'b', 'LineWidth', 2); % Brazo secundario

% --- Sostenedor (rojo) ---
SostenederoRojo_x = [4.5 3.3 3.3 4.5];
SostenederoRojo_y = [4.6 4.6 4.8 4.8];
plot(SostenederoRojo_x, SostenederoRojo_y, 'r', 'LineWidth', 2); % Sostenedor

% --- Cucharón (magenta) ---
cucharon_x = [1.3 1.3 1 0.5 0 1 1.3];
cucharon_y = [1.2 2.4 2.6 2.6 1 1 1.2];
plot(cucharon_x, cucharon_y, 'm', 'LineWidth', 2); % Cucharón

% --- Sostenedor (magenta) ---
SostenederoMagenta_x = [2.5 1 1 2.5 2.5];
SostenederoMagenta_y = [2.2 2.2 2.3 2.3 2.2];
plot(SostenederoMagenta_x, SostenederoMagenta_y, 'm', 'LineWidth', 2); % Sostenedero

% --- Sostenedor (negro) ---
SostenederoNegro_x = [4.5 2.5 2.5 4.5 4.5];
SostenederoNegro_y = [5.5 5.5 5.7 5.7 5.5];
plot(SostenederoNegro_x, SostenederoNegro_y, 'k', 'LineWidth', 1); % Sostenedero

% --- Ejes de referencia (opcional) ---
plot([0 12], [0 0], 'k--'); % Eje X
plot([0 0], [0 10], 'k--'); % Eje Y

hold off;
