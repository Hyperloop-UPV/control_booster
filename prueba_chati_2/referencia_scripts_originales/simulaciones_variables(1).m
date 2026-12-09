
%% 1. CONFIGURACION GENERAL

clc
clearvars
close all

nombre_modelo = 'PROTOTIPO1';
ejecutar_ensayos = false;


%% 2. DEFINICION DE ENSAYOS

%% 2.1 INCERTIDUMBRES DEL MOTOR

% Resistencia: +/- 2% y +/- 5%
factores_R = [0.95; 0.98; 1; 1.02; 1.05];

% Inductancias: +/- 2% y +/- 5%
factores_INDUC = [0.95; 0.98; 1; 1.02; 1.05];
factores_Ld = [0.95; 0.98; 1; 1.02; 1.05];
factores_Lq = [0.95; 0.98; 1; 1.02; 1.05];

% NOTA: INDUC es la inductancia del modelo simplificado.
% Ld y Lq se utilizaran si el modelo distingue ambos ejes.
% No variar simultaneamente las tres sin revisar la planta.

% Masa: +/- 2% y +/- 5%
factores_m = [0.95; 0.98; 1; 1.02; 1.05];

% Entrehierro: variaciones absolutas en mm
% Pendiente de confirmar rango de las nuevas tablas.
delta_airgap_mm = [];


%% 2.2 ERRORES DE SINCRONIZACION

% Error angular en grados
desfase_ang = [-5; -2; 0; 2; 5];

% Conversion a radianes
variaciones_angulo = deg2rad(desfase_ang);

% Velocidad inicial: +/- 2% y +/- 5%
factores_velocidad = [0.95; 0.98; 1; 1.02; 1.05];


%% 2.3 SENSORES

% RUIDO

% Desviacion tipica del ruido de corriente (A)
sigma_ruido_I = [0; 0.005; 0.01; 0.02];

% Ruido del sensor de velocidad (m/s)
sigma_ruido_v = [];


% OFFSET

% Offset en la medicion de corriente (A)
offsets_I = [-0.02; -0.01; 0; 0.01; 0.02];
% Offset de velocidad (m/s)
offsets_v = [];


% RETARDO

% Retardo de corriente (numero de muestras)
retardos_I = [0; 1; 2; 3];

% Retardo de velocidad (numero de muestras)
retardos_v = [];


% CUANTIZACION

% Resolucion del ADC de corriente (bits)
bits_ADC_I = [10; 12; 14; 16];

% Paso de cuantizacion de corriente (A)
paso_cuantizacion_I = [];


% SENSOR DE VELOCIDAD SICK SPEETEC

dx_sick = 100e-6;         % Resolucion [m]
T_latencia_sick = 2.9e-3; % Latencia [s]
Ts_velocidad = 1e-3;      % Lectura provisional [s]
x0_sick = 0;              % Origen inicial [m]
% Limites especificados por el fabricante
v_sick_max = 10;      % m/s
a_sick_max = 30;      % m/s^2
eps_sick = 0; % Error relativo de escala del SICK
K_error_sick = 1 + eps_sick; % Ganancia efectiva
% Desconocido hasta disponer de medidas
sigma_x_sick = 0;% Ruido equivalente de posicion [m]
%% 2.4 CONTROLADOR

% Variaciones de ganancias proporcionales
factores_Kp = [0.95; 0.98; 1; 1.02; 1.05];

% Variaciones de ganancias integrales
factores_Ki = [0.95; 0.98; 1; 1.02; 1.05];
% Pendiente de calcular ganancias nominales.

% Filtros
tipos_filtro_I = [ 0; 1; 2; 3];
fc_filtros_I = []; %frecuencias de corte que compararemos, en Hz.
ventanas_FIR = []; %números de muestras utilizadas por la media móvil.
ordenes_Butterworth = [];
% Pendiente de definir filtros a comparar.

%SENSORES

%% FILTROS SENSOR VELOCIDAD SICK
% Periodo de lectura del contador (provisional)
Ts_velocidad = 1e-3;
Fs_velocidad = 1/Ts_velocidad;
% FILTRO FIR DE MEDIA MOVIL
N_fir_sick = 8;
b_fir_sick = ones(1,N_fir_sick)/N_fir_sick;
% FILTRO IIR DE PRIMER ORDEN
fc_iir_sick = 50; % Hz, valor de prueba
a_iir_sick = exp(-2*pi*fc_iir_sick*Ts_velocidad);
b_iir_sick = 1-a_iir_sick;
den_iir_sick = [1 -a_iir_sick];
% ESTIMADOR ALFA-BETA
alpha_ab_sick = 0.25;
beta_ab_sick = 0.03;
% SELECTOR
% 0 = sin filtrar
% 1 = FIR
% 2 = IIR
% 3 = alfa-beta
modo_filtro_sick = 0;

%% 3. EJECUCION DE ENSAYOS

%[result_R,result_INDUC,result_masa,result_ang,result_vel] = estudio(R_nominal,INDUC,m,ang_elec_inicial,vel_inicial,factores_R,factores_INDUC,factores_m,variaciones_angulo,factores_velocidad)



%% 4. EXTRACCION DE RESULTADOS

magnitudes = {'v_real','id','iq','acel','F_total','u_max'};
titulos = {'Velocidad del pod','Id del pod','Iq del pod','acel del pod','F_total del pod','Tensión max'};
unidades = {'Velocidad (m/s)','Corriente d (A)','Corriente q (A)','acel (m/s^2)','Fuerza (N)','Tensión (V)' };
nombre_parametro = {'resistencia','inductancia','masa','angulo','vel'};

%graficar_ensayos(factores,magnitudes,titulos,unidades,resultados,parametro)



%% 5. COMPARACION DE RESULTADOS

% Pendiente.
