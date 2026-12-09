%% FUNCION DE COSTE Y ROBUSTEZ - BANCADA HYPERLOOP
% Esta primera ejecucion SOLO muestra el plan y los datos pendientes.
% No ejecuta ninguna simulacion del motor.
raiz_booster=fileparts(mfilename('fullpath'));
addpath(raiz_booster);
cfg=br_configurar();
plan=br_ejecutar(cfg,'plan');

%% Cuando hayas rellenado br_configurar.m y cargado las LUT reales:
% cfg=br_configurar();
% [cfg,informe]=br_preparar_modelo(cfg);
% open_system(cfg.model.prepared_path); % revisar copia y conexiones
% cfg.model.ready_confirmed=true;      % solo tras revisar la planta
% br_auditar_modelo(cfg,true);
% resultados=br_ejecutar(cfg,'buscar');

%% Graficas de los peores casos encontrados:
% br_graficar_ensayo(resultados.stress(1).worst_trace);
% br_graficar_ensayo(resultados.montecarlo.worst_trace);

%% Comprobaciones de software que NO usan la planta:
% addpath(fullfile(raiz_booster,'tests')); ejecutar_pruebas(false);
% demo=br_demo(); % datos ficticios; no representa el booster
