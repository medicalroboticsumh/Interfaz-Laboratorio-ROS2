% =========================================================================
% SCRIPT: graficar_fuerzas_onrobot.m
% Grafica un CSV guardado por la interfaz (columnas t, fx, fy, fz).
% Si 'nombreArchivo' está vacío, abre un diálogo para elegir el archivo.
% =========================================================================

clear; clc; close all;

%% 1. ELEGIR Y CARGAR EL CSV
nombreArchivo = '';   % p. ej. '/home/quir-fano/Interfaz_Code/registros_fuerza/fuerzas_20261211_112430.csv'

if isempty(nombreArchivo)
    carpeta = fullfile(fileparts(mfilename('fullpath')), 'registros_fuerza');
    [f, p] = uigetfile(fullfile(carpeta, '*.csv'), 'Elige el CSV de fuerzas');
    if isequal(f, 0), return; end
    nombreArchivo = fullfile(p, f);
end

tabla = readtable(nombreArchivo);
if height(tabla) < 2
    error('El archivo "%s" no tiene datos.', nombreArchivo);
end

t  = tabla.t;
Fx = tabla.fx;
Fy = tabla.fy;
Fz = tabla.fz;
F_mag = sqrt(Fx.^2 + Fy.^2 + Fz.^2);

fprintf('%d muestras, %.2f s, %.1f Hz de media\n', numel(t), t(end), (numel(t) - 1) / t(end));

%% 2. GRAFICAR
[~, nombre] = fileparts(nombreArchivo);
figure('Name', nombre, 'NumberTitle', 'off', 'Color', 'w');

subplot(2, 1, 1);
plot(t, Fx, 'r', t, Fy, 'g', t, Fz, 'b', 'LineWidth', 1.2);
grid on;
ylabel('Fuerza (N)');
legend('F_x', 'F_y', 'F_z', 'Location', 'best');
title(strrep(nombre, '_', '\_'));

subplot(2, 1, 2);
plot(t, F_mag, 'k', 'LineWidth', 1.2);
grid on;
xlabel('Tiempo (s)');
ylabel('|F| (N)');
legend('|F|', 'Location', 'best');
