function [sig, meta] = br_simular(cfg, candidate, scenario)
% BR_SIMULAR Un ensayo sobre el SLX instrumentado. No cambia el original.
% SimulationInput aplica nominales -> escenario -> ganancias -> derivados.
% La misma semilla de escenario se comparte entre candidatos (comparacion
% con numeros aleatorios comunes). Las fases usan semillas diferentes.
% max_step debe ser suficientemente pequeno para observar picos; logging
% continuo de limites no garantiza encontrar picos entre pasos del solver.
persistent auditCfg auditStamp auditReport
stamp=[];
if isfield(cfg.model,'prepared_path')
    listing=dir(cfg.model.prepared_path);
    if ~isempty(listing), stamp=[listing(1).datenum listing(1).bytes]; end
end
changed=true;
if ~isempty(auditCfg) && isequaln(auditCfg,cfg) && isequal(auditStamp,stamp)
    changed=~bdIsLoaded(cfg.model.name);
    if ~changed, changed=strcmp(get_param(cfg.model.name,'Dirty'),'on'); end
end
if changed
    report=br_auditar_modelo(cfg,true);
    auditCfg=cfg; auditStamp=stamp; auditReport=report;
else
    report=auditReport;
end
mdl=cfg.model.name;
p=cfg.model.parameters;
if isfield(scenario,'values')
    fs=fieldnames(scenario.values);
    for j=1:numel(fs), p.(fs{j})=scenario.values.(fs{j}); end
end
if ~isfield(p,'BR_VDQ_LIMIT'), p.BR_VDQ_LIMIT=cfg.limits.voltage_dq; end
p.BR_X_END=cfg.eval.x_start+cfg.eval.length;
names=cfg.gains.names;
assert(numel(names)==6 && numel(candidate.K)==6,'BR:Gains','Se esperaban 6 ganancias.');
for j=1:6, p.(names{j})=candidate.K(j); end
p.(cfg.filters.variable)=candidate.filter_id;
% Derivados: recalcular SIEMPRE cuando cambien sus parametros primitivos.
p.K_error_sick=1+p.eps_sick;
assert(p.Ts_velocidad>0 && p.Ts_corriente>0,'BR:Ts','Muestreo debe ser positivo.');
assert(p.N_fir_sick>=1 && p.N_fir_sick==fix(p.N_fir_sick),'BR:FIR','N FIR entero >=1.');
assert(p.fc_iir_sick>0 && p.fc_iir_sick<0.5/p.Ts_velocidad, ...
    'BR:IIR','fc IIR debe estar entre 0 y Nyquist.');
p.b_fir_sick=ones(1,p.N_fir_sick)/p.N_fir_sick;
p.a_iir_sick=exp(-2*pi*p.fc_iir_sick*p.Ts_velocidad);
p.b_iir_sick=1-p.a_iir_sick; p.den_iir_sick=[1 -p.a_iir_sick];
p.Fs_velocidad=1/p.Ts_velocidad;
assert(p.N_retardo_corriente>=0 && p.N_retardo_corriente==fix(p.N_retardo_corriente), ...
    'BR:Delay','N_retardo_corriente debe ser entero no negativo.');
assert(p.V_ADC_max>p.V_ADC_min && p.paso_cuantizacion_I>0, ...
    'BR:ADC','Rango/intervalo ADC invalidos (las magnitudes son VOLTIOS).');
assert(p.BR_VDQ_LIMIT>0 && p.BR_VDQ_LIMIT<=cfg.limits.voltage_dq, ...
    'BR:Voltage','Disponibilidad BR_VDQ_LIMIT fuera del limite fisico configurado.');
assert(p.BR_IQ_MAX>p.BR_IQ_MIN,'BR:Iq','Limites iq no ordenados.');
assert(candidate.filter_id>=0 && candidate.filter_id<=3 && candidate.filter_id==fix(candidate.filter_id), ...
    'BR:Filter','Filtro debe ser 0,1,2 o3.');
% Tracking opcional; Ti=Kp/Ki es una hipotesis de diseno, no ajuste validado.
if isfield(cfg.model,'antiwindup') && cfg.model.antiwindup
    assert(all(candidate.K([1 3 5])>0),'BR:TrackingGain', ...
        'Tracking Ki/Kp requiere Kp positivos en d, q y velocidad.');
    mult=1; if isfield(cfg.model,'tracking_multiplier'), mult=cfg.model.tracking_multiplier; end
    p.BR_KT_D=mult*candidate.K(2)/candidate.K(1);
    p.BR_KT_Q=mult*candidate.K(4)/candidate.K(3);
    p.BR_KT_V=mult*candidate.K(6)/candidate.K(5);
end
s=double(scenario.seed);
for j=1:3, p.(sprintf('BR_SEED_I%d',j))=mod(s+104729*j,2^31-2)+1; end
p.BR_SEED_SICK=mod(s+130363,2^31-2)+1;
[p.BR_FI,p.BR_FV]=localFaultParameters(scenario,cfg,p);
% model workspace tiene precedencia sobre el global. Aplicar en el ambito
% existente si ahi vive la variable; nunca dejar overrides silenciosamente inertes.
mw=get_param(mdl,'ModelWorkspace');
in=Simulink.SimulationInput(mdl);
fs=fieldnames(p);
for j=1:numel(fs)
    value=p.(fs{j});
    assert(~isempty(value),'BR:EmptyParameter','Parametro vacio: %s.',fs{j});
    if hasVariable(mw,fs{j})
        in=in.setVariable(fs{j},value,'Workspace',mdl);
    else
        in=in.setVariable(fs{j},value);
    end
end
in=in.setModelParameter('StopTime',num2str(cfg.model.stop_time,17), ...
    'SignalLogging','on','SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
if isfield(cfg.model,'max_step') && isfinite(cfg.model.max_step)
    in=in.setModelParameter('MaxStep',num2str(cfg.model.max_step,17));
end
if isfield(cfg.model,'solver') && ~isempty(cfg.model.solver)
    in=in.setModelParameter('Solver',cfg.model.solver);
end
if isfield(cfg.model,'extra_input') && ~isempty(cfg.model.extra_input)
    in=cfg.model.extra_input(in,cfg,candidate,scenario);
end
tic; out=sim(in); elapsed=toc;
if any(strcmp(out.who,'ErrorMessage'))
    err=out.get('ErrorMessage'); if ~isempty(err), error('BR:Simulation','%s',err); end
end
[sig,extract]=br_extraer(out,cfg);
% No duplicar las LUT en cada resultado: el cfg de campana las conserva una
% vez. Guardar solo parametros pequenos y overrides necesarios para repetir.
small=struct(); fields=fieldnames(p);
for j=1:numel(fields)
    value=p.(fields{j});
    if isnumeric(value) && numel(value)<=256 && ...
            ~startsWith(fields{j},'BR_FORCE_') && ~startsWith(fields{j},'BR_DRAG_')
        small.(fields{j})=value;
    end
end
meta=struct('elapsed',elapsed,'model',mdl,'scenario_id',scenario.id, ...
    'candidate_id',candidate.id,'seed',scenario.seed,'audit',report, ...
    'extraction',extract,'parameters_small',small,'candidate',candidate, ...
    'scenario',scenario,'nominal_parameters_in','campaign cfg.model.parameters', ...
    'angle_source', ...
    sprintf('plant angle + %.17g rad bias; estimator pending',p.BR_THETA_ERROR), ...
    'inverter','limited voltage command; switching inverter pending');
end

function [I,V]=localFaultParameters(s,cfg,p)
% Matrices 5x5: [inicio fin mag_fase1 mag_fase2 mag_fase3].
I=zeros(5,5); V=I; I(:,1:2)=Inf; V(:,1:2)=Inf;
I(2,3:5)=1; V(2,3:5)=1;
if ~isfield(s,'fault') || isempty(s.fault), return; end
seen=false(2,5); kinds={'bias','scale','dropout','stuck','delay'};
buffer=4096; if isfield(cfg.model,'fault_max_samples'), buffer=cfg.model.fault_max_samples; end
for j=1:numel(s.fault)
    f=s.fault(j); if isfield(f,'enabled') && ~f.enabled, continue; end
    typ=find(strcmp(kinds,f.type)); assert(numel(typ)==1,'BR:Fault','Fallo no implementado.');
    ch=find(strcmp({'current','speed'},f.channel));
    assert(numel(ch)==1,'BR:Fault','Canal no implementado.');
    assert(~seen(ch,typ),'BR:Fault','Solo un evento por tipo/canal en esta version.'); seen(ch,typ)=true;
    assert(isfinite(f.start) && isfinite(f.duration) && f.start>=0 && f.duration>0, ...
        'BR:FaultTime','Inicio/duracion de fallo invalidos.');
    mag=f.magnitude;
    if typ==2, mag=f.factor; end
    if isscalar(mag), mag=repmat(mag,1,3); end
    assert(isnumeric(mag) && numel(mag)==3 && all(isfinite(mag)), ...
        'BR:FaultMagnitude','Magnitud debe ser escalar o vector de 3 fases.');
    if ch==2, assert(all(mag==mag(1)),'BR:FaultMagnitude','Velocidad requiere escalar.'); end
    if typ==5
        Ts=p.Ts_corriente; if ch==2, Ts=p.Ts_velocidad; end
        assert(mag(1)>=0 && ceil(mag(1)/Ts)<buffer,'BR:FaultDelay','Retardo excede buffer configurado.');
        assert(all(mag==mag(1)),'BR:FaultDelay','Retardo comun al canal requerido.');
    end
    row=[f.start f.start+f.duration reshape(mag,1,3)];
    if ch==1, I(typ,:)=row; else, V(typ,:)=row; end
end
end
