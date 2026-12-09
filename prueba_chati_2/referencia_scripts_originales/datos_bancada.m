%% PARAMETROS ELECTRICOS
Resistencia = [];
INDUC = [];
Ld = [];
Lq = [];

%% PARAMETROS MECANICOS
m = [];
v0 = [];
V_REF = [];
airgap = 5;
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
V_ADC_max = [];   % A
V_ADC_min = [];   % A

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

%% RETARDOS SENSORES CORRIENTE

N_retardo_corriente = [];  % Muestras.

% T_retardo_corriente = N_retardo_corriente * Ts_corriente;