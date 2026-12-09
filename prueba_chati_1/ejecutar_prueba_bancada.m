%% Cargar tablas y simular CONTROLADOR + PLANTA + POD.
% Necesita MATLAB + Simulink y los otros archivos en esta misma carpeta.
carpeta = fileparts(mfilename('fullpath'));
run(fullfile(carpeta,'datos_bancada_TEST.m'));
modelo = 'PROTOTIPO1_TEST_SIN_ESTIMACION';
load_system(fullfile(carpeta,[modelo,'.slx']));
set_param(modelo,'StopTime','0.25');
open_system(modelo);

fprintf('\nIniciando simulacion nominal de prueba (0.25 s)...\n');
simOut_TEST = sim(modelo); %#ok<NASGU>
fprintf('Simulacion completada; revisa las senales en los Scopes.\n');
