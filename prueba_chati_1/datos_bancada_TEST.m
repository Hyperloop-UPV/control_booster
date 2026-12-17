%% PRUEBA FUNCIONAL DE CONTROLADOR + PLANTA + POD
% Datos FICTICIOS, NO sirven para validar el motor fisico de Hyperloop.
% Ejecutar antes de simular PROTOTIPO1_TEST_SIN_ESTIMACION.slx

%% 1. PARAMETROS ELECTRICOS FICTICIOS
Resistencia = 0.373;         % Ohm, resistencia por fase
INDUC = 2.0e-3;             % H, inductancia por fase en RL simplificado
Ld = INDUC;                 % H, solo para futuros modelos dq
Lq = INDUC;                 % H, solo para futuros modelos dq
Vdc_prueba = 48;            % V, alimentacion DC ficticia del inversor
Vmax_dq_prueba = Vdc_prueba/sqrt(3); % V; 27.71 V, suponiendo SVPWM

%% 2. PARAMETROS MECANICOS
m = 12;                      % kg
v0 = 0.5;                    % m/s; no son km/h
x0 = 0;
V_REF_kmh = 15;              % km/h
V_REF = V_REF_kmh/3.6;       % m/s, CONVERSION OBLIGATORIA
airgap = 5;                 % mm (eje de la tabla drag)
Tramo_bancada = 0.50;        % m
N_EMS = 1;                  % Una sola unidad (no escalamos la LUT)
ID_REF = 0;                 % A
I_max = 90;
tau_polar_real = 0.096;
%% 3. GANANCIAS PI DE PRUEBA
% Planta RL por fase: G(s) = 1/(L*s+R)
% Ajuste PI orientativo: Kp = L*wc, Ki = R*wc
% Modelo ideal sin saturacion: tau = 1/wc = 3.18 ms, t_est(2%%) = 12.45 ms.
% KV_P y KV_I son HEURISTICOS: no se les asigno tiempo de respuesta.
fc_corriente = 50;          % Hz, frecuencia de cruce nominal objetivo
wc_corriente = 2*pi*fc_corriente;
KD_P = INDUC*wc_corriente;  % V/A   = 0.6283
KD_I = Resistencia*wc_corriente; % V/(A*s) = 125.66
KQ_P = KD_P;                % V/A
KQ_I = KD_I;                % V/(A*s)
KV_P = 30;                  % A/(m/s), ajuste exterior heuristico
KV_I = 45;                  % A/m, ajuste exterior heuristico

%% 4. LOOKUP 3D: FUERZA [FP, Imax, fase corriente]
% FP = mod(x/0.096,2). Asi theta_e=pi*FP en radianes.
% Fase corriente = mod(atan2(ibeta,ialpha),2*pi), en radianes.
% F=Kf*Imax*sin(theta_i-theta_e). Positivo si iq>0.
% La fuerza puede ser negativa si hay desfase incorrecto: NO se fuerza a 0.
FP_bp   = linspace(0,2,33);          % adimensional, 0...2
Imax_bp = [0 5 10 15 20 25 30 40 50 60 75 100]; % A pico
Fase_bp = linspace(0,2*pi,49);       % rad, 0...2*pi
Kf_prueba = 5.5;                     % N/A, ficticio por 1 EMS
[FP_G,I_G,FASE_G] = ndgrid(FP_bp,Imax_bp,Fase_bp);
FUERZA_LUT = Kf_prueba.*I_G.*sin(FASE_G-pi.*FP_G); % N, 33x12x49

%% 5. LOOKUP 2D: DRAG EQUIVALENTE [velocidad, airgap]
% Modelo inventado de resistencia equivalente dependiente del entrehierro.
% NO interpretarlo como un modelo aerodinamico real.
vel_bp_drag = 0:0.5:10;      % m/s, coincide con salida del POD
gap_bp_drag = [3 4 5 6 7]; % mm, incluye airgap=5
[VEL_G,GAP_G] = ndgrid(vel_bp_drag,gap_bp_drag);
DRAG_LUT = 0.30.*VEL_G.^2.*(5./GAP_G).^2; % N, 21x5

%% 6. VARIABLES DE ESTIMACION/SENSORES: SOLO PARA EVITAR INDEFINIDOS
%ADC
V_ADC_max = 3.3;            % V; el bloque de saturacion limita VOLTAJE
V_ADC_min = 0;           % V
Ts_corriente = 1e-4;        % s
bits_ADC_I = 16;            % bits 
I_nom_a = 150;
I_nom_b = 150;
I_nom_c = 200;
% SENSIBILIDADES
K_ia = 4/I_nom_a;
K_ib = 4/I_nom_b;
K_ic = 4/I_nom_c;
% ACONDICIONAMIENTO ANALOGICO
V_margen = 0.15;
G_sens_Va = (V_ADC_max-V_ADC_min-2*V_margen)/(2*K_ia*I_nom_a);
G_sens_Vb = (V_ADC_max-V_ADC_min-2*V_margen)/(2*K_ib*I_nom_b);
G_sens_Vc = (V_ADC_max-V_ADC_min-2*V_margen)/(2*K_ic*I_nom_c);
V_offset_sens = (V_ADC_max+V_ADC_min)/2;


paso_cuantizacion_I = (V_ADC_max-V_ADC_min)/(2^bits_ADC_I-1); % V, no A
K_ia = 4/150; K_ib = 4/150; K_ic = 4/200; % V/A
Voff_ia = 0; Voff_ib = 0; Voff_ic = 0; % V
Voff_max = 0.030;           % V
sigmaV_ia = 0.2; sigmaV_ib = 0.1; sigmaV_ic = 0.15; % V
eps_ia = 0; eps_ib = 0; eps_ic = 0;
dx_sick = 100e-6;          % m
T_latencia_sick = 2.9e-3; % s
Ts_velocidad = 1e-3;       % s

x0_sick = x0 - v0*Ts_velocidad;    % m
v_sick_max = 10;           % m/s
a_sick_max = 30;           % m/s^2
eps_sick = 0;
K_error_sick = 1+eps_sick;
sigma_x_sick = 0;          % m
N_retardo_corriente = 1;   % muestras, sin retardo
%FIR
N_fir_sick = 8;
b_fir_sick = ones(1,N_fir_sick)/N_fir_sick;
%IIR
fc_iir_sick = 50;           % Hz
a_iir_sick = exp(-2*pi*fc_iir_sick*Ts_velocidad);
b_iir_sick = 1-a_iir_sick;
den_iir_sick = [1 -a_iir_sick];
%ALPHA_BETA
alpha_ab_sick = 0.25;
beta_ab_sick = 0.03;
%BUTTERWORTH

modo_filtro_sick = 0;
% SENSOR DE VELOCIDAD SICK MODIFICACIONES

dx_sick = 100e-6;       % Resolucion espacial [m]
delay_sick = 2.9e-3;    % Latencia [s]
T_internal_sick = 330e-6; % Exploracion interna [s]

Ts_pulsos = 1e-7;       % Paso para simular pulsos [s]
%% 7. VALIDACIONES DE ENTRADAS
assert(isequal(size(FUERZA_LUT),[numel(FP_bp),numel(Imax_bp),numel(Fase_bp)]));
assert(isequal(size(DRAG_LUT),[numel(vel_bp_drag),numel(gap_bp_drag)]));
assert(all(isfinite(FUERZA_LUT(:))) && all(isfinite(DRAG_LUT(:))));
assert(V_REF < v_sick_max);

fprintf('Prueba cargada: v0=%.3f m/s, Vref=%.3f m/s, R=%.2f Ohm, L=%.4f H\n',v0,V_REF,Resistencia,INDUC);
fprintf('LUT Fuerza: %dx%dx%d; LUT Drag: %dx%d\n',size(FUERZA_LUT),size(DRAG_LUT));
fprintf('F(0,40A,pi/2)=%.1f N; Drag(4m/s,5mm)=%.1f N\n', ...
    interpn(FP_bp,Imax_bp,Fase_bp,FUERZA_LUT,0,40,pi/2), ...
    interpn(vel_bp_drag,gap_bp_drag,DRAG_LUT,4,5));

