function cfg = br_configurar()
%BR_CONFIGURAR Editar esta copia con los datos reales ANTES de simular.
% NaN = dato pendiente. Ningun NaN se sustituye automaticamente por un dato
% fisico inventado. Las cifras de presupuesto, pesos y +/-20% son decisiones
% iniciales de diseno, no limites recomendados por un fabricante.
root=fileparts(mfilename('fullpath'));
cfg.version='2.0.0';
cfg.model.source=fullfile(root,'modelo_original','PROTOTIPO1(4).slx');
cfg.model.work_dir=fullfile(root,'modelo_trabajo');
cfg.model.name='PROTOTIPO1_ROBUSTO';
cfg.model.prepared_path=fullfile(cfg.model.work_dir,[cfg.model.name '.slx']);
cfg.model.use_builtin_instrumentation=true;
cfg.model.parameterize_luts=true;
cfg.model.connect_measured=true;
cfg.model.stop_at_exit=true;
cfg.model.ready_confirmed=false; % true SOLO tras sustituir LUT demo y revisar planta
cfg.model.discretize=false;      % version continua inicial; probar discreta despues
cfg.model.antiwindup=false;      % alternativa tracking incluida, revisar Kt
cfg.model.tracking_multiplier=1;
cfg.model.parameter_workspace='global';
cfg.model.stop_time=NaN;         % s: horizonte suficiente para recorrer todo el tramo
cfg.model.max_step=NaN;          % s: resolver la dinamica electrica y sus picos
cfg.model.solver='ode23t';       % eleccion inicial revisable
cfg.model.fault_max_samples=4096;
cfg.model.extra_prepare=[];     % funcion .m f(mdl,cfg) para adaptar futuras versiones
cfg.model.extra_input=[];       % @(simIn,cfg,candidate,scenario) -> simIn
cfg.model.fast_restart=false;   % true se rechaza: requiere ejecutor por lotes compatible

% Variables NOMINALES que el modelo de verdad consume (case sensitive).
p.Resistencia=NaN; p.INDUC=NaN; p.m=NaN;
p.v0=NaN; p.x0_model=0; p.V_REF=NaN; p.ID_REF=0;
p.airgap=NaN;                  % unidad EXACTA de las nuevas LUT: pendiente
p.N_EMS=1; p.F_const=0;
p.BR_THETA_ERROR=0;             % rad, sesgo angular del FOC; planta conserva su angulo
p.BR_GEOMETRY_DENOMINATOR=NaN;  % m, x/denominador mod 2; confirmar significado
p.BR_FORCE_TABLE=[]; p.BR_FORCE_FP=[]; p.BR_FORCE_I=[]; p.BR_FORCE_PHASE=[];
p.BR_DRAG_TABLE=[]; p.BR_DRAG_V=[]; p.BR_DRAG_GAP=[];
p.BR_IQ_MIN=0; p.BR_IQ_MAX=NaN; % limites de consigna iq, no rating del TAMURA
p.V_ADC_min=NaN; p.V_ADC_max=NaN; % V, aunque el script previo dice A
p.Ts_corriente=NaN; p.paso_cuantizacion_I=NaN; % s y V en modelo recibido
p.N_retardo_corriente=NaN;
p.K_ia=4/150; p.K_ib=4/150; p.K_ic=4/200; % verificar referencia/fase real
p.Voff_ia=0; p.Voff_ib=0; p.Voff_ic=0;
p.sigmaV_ia=0; p.sigmaV_ib=0; p.sigmaV_ic=0;
p.eps_ia=0; p.eps_ib=0; p.eps_ic=0;
p.dx_sick=100e-6; p.T_latencia_sick=2.9e-3;
p.Ts_velocidad=1e-3; p.x0_sick=0;
p.eps_sick=0; p.K_error_sick=1; p.sigma_x_sick=0;
p.N_fir_sick=8; p.fc_iir_sick=50;
p.alpha_ab_sick=0.25; p.beta_ab_sick=0.03;
p.modo_filtro_sick=0;
cfg.model.parameters=p;
% Anadir aqui parametros de las LUT o mediante extra_prepare/extra_input.
% No se hace run(datos_bancada.m) en cada ensayo: borraria los overrides.

cfg.gains.names={'KD_P','KD_I','KQ_P','KQ_I','KV_P','KV_I'};
cfg.gains.theory=nan(1,6);       % ganancias calculadas teoricamente
cfg.gains.active=true(1,6);     % solo velocidad: [0 0 0 0 1 1]
cfg.gains.lower_factor=0.80;    % modificables por ganancia (1x6)
cfg.gains.upper_factor=1.20;
cfg.filters.variable='modo_filtro_sick';
cfg.filters.modes=0:3;          % 0 cruda,1 FIR,2 IIR,3 alfa-beta

% Requisitos de ensayo. Llegada = entrada en banda confirmada, sostenida.
cfg.eval.x_start=0;            % m, inicio del recorrido activo evaluado
cfg.eval.length=NaN;           % m, LONGITUD UTIL DEL BOOSTER
cfg.eval.v_target=NaN;         % m/s, no km/h (dividir km/h por 3.6)
cfg.eval.speed_band_abs=NaN;   % m/s, tolerancia de llegada a elegir
cfg.eval.speed_band_rel=0.02;  % ejemplo 2%; banda=max(abs,rel*objetivo)
cfg.eval.settle_hold=NaN;      % s, tiempo minimo continuo en banda
cfg.eval.deadline_fraction=0.50;
cfg.eval.hold_to_end=true;
cfg.eval.time_limit=NaN;       % opcional tiempo maximo, NaN=deshabilitado

cfg.limits.current_peak=nan(1,3); % A pico REAL por fase, no valor nominal sensor
cfg.limits.voltage_dq=NaN;        % V, modulo dq disponible/fisico
cfg.limits.overspeed=NaN;         % m/s absoluto opcional
cfg.limits.acceleration=NaN;      % m/s^2 absoluto opcional
cfg.limits.current_rms=nan(1,3);  % A RMS sobre todo el tramo, opcional
cfg.limits.current_i2t=nan(1,3);  % A^2*s sobre el tramo, no modelo termico completo
cfg.limits.current_abs_tolerance=0;
cfg.limits.voltage_abs_tolerance=0;

cfg.cost.scales.v=NaN; cfg.cost.scales.i=NaN; cfg.cost.scales.u=NaN;
cfg.cost.weights=struct('speed',1,'terminal',2,'id',0.5,'iq',0.5,...
    'effort',0.05,'slew',0.001,'gains',0.2);
% id/iq se evaluan mediante la rama diagnostica REAL del modelo preparado.
% weights.speed=0 es alternativa solo velocidad final + restricciones.

% Rangos absolutOs de incertidumbre. Marcar enabled=true y RELLENARLOS.
% Los limites +/-5% del script viejo son hipotesis, no tolerancias verificadas.
template=struct('name','','binding','','nominal',NaN,'lower',NaN,'upper',NaN,...
    'distribution','uniform','sigma',NaN,'enabled',false,'integer',false);
names={'Resistencia','INDUC','m','v0','airgap','Voff_ia','Voff_ib','Voff_ic',...
    'sigmaV_ia','sigmaV_ib','sigmaV_ic','N_retardo_corriente',...
    'T_latencia_sick','eps_sick','sigma_x_sick','BR_VDQ_LIMIT','BR_THETA_ERROR'};
cfg.uncertainty=repmat(template,1,numel(names));
for k=1:numel(names)
    cfg.uncertainty(k).name=names{k}; cfg.uncertainty(k).binding=names{k};
    if isfield(p,names{k}),cfg.uncertainty(k).nominal=p.(names{k});end
    cfg.uncertainty(k).integer=strcmp(names{k},'N_retardo_corriente');
end
cfg.sampling.correlation=[];  % correlacion LATENTE gaussiana, IID solamente
cfg.sampling.accept=[];       % funcion .m named(values)->logical, validez fisica
cfg.sampling.max_attempts=100000;
cfg.sampling.allow_nominal_only=false; % evita declarar robustez sin incertidumbre
cfg.sampling.distribution_confirmed=false; % requisito para interpretar probabilidad
cfg.sampling.training_method='lhs';

% Errores graves acumulados: mismos nombres pero rangos severos separados.
cfg.stress.ranges=cfg.uncertainty;
ft=struct('name','','enabled',false,'channel','speed','type','bias',...
    'start',NaN,'duration',NaN,'magnitude',NaN,'factor',1);
cfg.stress.faults=repmat(ft,1,5);
cfg.stress.faults(1).name='sesgo_corriente';
cfg.stress.faults(1).channel='current'; cfg.stress.faults(1).type='bias';
cfg.stress.faults(2).name='perdida_velocidad'; cfg.stress.faults(2).type='dropout';
cfg.stress.faults(3).name='velocidad_congelada'; cfg.stress.faults(3).type='stuck';
cfg.stress.faults(3).magnitude=0; % no se utiliza en stuck
cfg.stress.faults(4).name='ganancia_corriente';
cfg.stress.faults(4).channel='current'; cfg.stress.faults(4).type='scale';
cfg.stress.faults(4).magnitude=0; % scale utiliza factor
cfg.stress.faults(5).name='retardo_extra_velocidad'; cfg.stress.faults(5).type='delay';
% magnitude: A (current bias), m/s (speed bias/dropout), s (delay).
% factor: multiplicador para scale. Fallos desactivados hasta definirlos.
cfg.stress.enabled=true;
cfg.stress.n=16;
cfg.stress.on_finalists=3;
cfg.stress.adversarial_budget=24; % por finalista, busqueda adicional dirigida

% Presupuestos computacionales (NO resultados experimentales).
cfg.search.candidates=48;
cfg.search.keep_nominal=8;
cfg.search.training=24;        % se aumenta a >=2*d+3 para cubrir extremos
cfg.search.finalists=3;
cfg.search.validation=48;      % escenarios distintos a los de seleccion inicial
cfg.search.ensure_filter_coverage=true;
cfg.search.local_refine=12;    % candidatos adicionales alrededor mejores
cfg.search.refine_radius=0.04; % desplazamiento relativo logaritmico acotado
cfg.robust.weights=[0.4 0.4 0.2]; % media, CVaR, peor coste observado
cfg.robust.tail_fraction=0.10;    % CVaR empirico peor 10%; no usa probabilidad LHS
cfg.mc.n=300;                    % una sola ganancia ya congelada
cfg.mc.confidence=0.95;
cfg.mc.failure_target=0.01;       % aspiracion, no promesa

cfg.seed=231126;
cfg.execution.output_dir=fullfile(root,'resultados');
cfg.execution.max_simulations=1600;
cfg.execution.max_wall_seconds=7200; % parar entre corridas, no matar una corrida
cfg.execution.seconds_per_run=NaN;   % rellenar tras medir una simulacion nominal
cfg.execution.resume=true;
cfg.execution.keep_traces='all';    % 'none' ahorra disco; metricas siempre
cfg.execution.runner=@br_simular;
cfg.execution.mode='simulink';      % demo usa trazas sinteticas, etiquetas distintas
cfg.execution.early_reject=false;   % solo tras infraccion; no comparar medias parciales

% Registro. Picos electricos mantienen malla ORIGINAL (sin decimacion).
fields={'x','v','iabc','vdq_pre','vdq_apl','vref','id','iq','idref','iqref','a','f','vmed'};
for k=1:numel(fields),cfg.logging.names.(fields{k})=['BR_' fields{k}];end
cfg.logging.interpolation=struct('x','linear','v','linear','iabc','linear',...
    'vdq_pre','linear','vdq_apl','linear','vref','previous',...
    'id','linear','iq','linear','idref','previous','iqref','linear',...
    'vmed','previous','a','linear','f','linear');
cfg.logging.names.theta_error='BR_theta_error';
cfg.logging.interpolation.theta_error='previous';
cfg.logging.hold_to_end={'vref','idref','theta_error','vmed'};
end
