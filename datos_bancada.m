%% PARAMETROS ELECTRICOS
Resistencia = [];
INDUC = [];
Ld = [];
Lq = [];

%% PARAMETROS MECANICOS
m = 12;%Kg
v0 = 0.5;%m/s
V_REF = 4;%m/s
airgap = 5;%mm
Tramo_bancada = 0.5;%m

%% CONFIGURACION
N_EMS = 1;
ID_REF = 0;

%% GANANCIAS
KD_P = [];
KD_I = [];
KQ_P = [];
KQ_I = [];
KV_P = [];
KV_I = [];

%% SENSORES
%SENSOR CORRIENTE
Ts_corriente = [];          % s
paso_cuantizacion_I = [];   % A
% Sensibilidad nominal [V/A]
K_ia = 4/150;
K_ib = 4/150;
K_ic = 4/200;
% Offset nominal inicial [V]
Voff_ia = 0;
Voff_ib = 0;
Voff_ic = 0;
% Limite de offset del catalogo [V]
Voff_max = 0.030;
% Desviacion tipica del ruido [V]
% Desconocida: cero en la simulacion nominal
sigmaV_ia = 0;
sigmaV_ib = 0;
sigmaV_ic = 0;
% Error relativo de ganancia
% Nominalmente cero; estudiar despues
eps_ia = 0;
eps_ib = 0;
eps_ic = 0;
%SENSOR VELOCIDAD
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
N_retardo_corriente = [];  % Muestras.

% T_retardo_corriente = N_retardo_corriente * Ts_corriente;
%% MICROCONTROLADOR
f_CPU = 550e6;     % Frecuencia maxima del procesador

%% ADC
N_bits = 16;
N_levels = 2^N_bits;
V_ADC_ref = 3.3;   % Provisional, pendiente de confirmar
Delta_V = V_ADC_ref/N_levels;