function report = br_auditar_modelo(cfg, strict)
% BR_AUDITAR_MODELO Control de preparacion. No ejecuta la simulacion.
% strict=true: bloquear planta no confirmada, callbacks peligrosos,
% parametros requeridos vacios y escenarios que no afectan a ningun bloque.
if nargin<2, strict=false; end
report=struct('ready',true,'errors',{{}},'warnings',{{}},'bindings',{{}});
if ~isfield(cfg.model,'ready_confirmed') || ~cfg.model.ready_confirmed
    report.errors{end+1}='Completa LUT y revision fisica antes de ready_confirmed=true.';
end
required={'Resistencia','INDUC','m','v0','x0_model','V_REF','ID_REF', ...
 'BR_IQ_MAX','BR_IQ_MIN','Ts_corriente','Ts_velocidad','V_ADC_min','V_ADC_max', ...
 'paso_cuantizacion_I','N_retardo_corriente','F_const','airgap', ...
 'K_ia','K_ib','K_ic','dx_sick','T_latencia_sick','x0_sick', ...
 'Voff_ia','Voff_ib','Voff_ic','sigmaV_ia','sigmaV_ib','sigmaV_ic', ...
 'eps_ia','eps_ib','eps_ic','eps_sick','sigma_x_sick','N_fir_sick', ...
 'fc_iir_sick','alpha_ab_sick','beta_ab_sick','BR_GEOMETRY_DENOMINATOR','BR_THETA_ERROR'};
p=cfg.model.parameters;
for k=1:numel(required)
    f=required{k};
    value=[]; if isfield(p,f), value=p.(f); end
    if ~isnumeric(value) || isempty(value) || any(~isfinite(value(:)))
        report.errors{end+1}=['Parametro nominal pendiente: ' f]; %#ok<AGROW>
    end
end
if isfield(cfg.model,'parameterize_luts') && cfg.model.parameterize_luts
    defs={{'BR_FORCE_TABLE','BR_FORCE_FP','BR_FORCE_I','BR_FORCE_PHASE'}, ...
          {'BR_DRAG_TABLE','BR_DRAG_V','BR_DRAG_GAP'}};
    for z=1:numel(defs)
        fields=defs{z}; dims=zeros(1,numel(fields)-1); valid=true;
        for j=2:numel(fields)
            f=fields{j}; val=[]; if isfield(p,f), val=p.(f); end
            if ~isnumeric(val) || ~isvector(val) || numel(val)<2 || ...
                    any(~isfinite(val(:))) || any(diff(val(:))<=0)
                report.errors{end+1}=['Eje LUT pendiente/no creciente: ' f]; valid=false;
            else, dims(j-1)=numel(val); end
        end
        f=fields{1}; val=[]; if isfield(p,f), val=p.(f); end
        if isempty(val) || ~isnumeric(val) || any(~isfinite(val(:)))
            report.errors{end+1}=['Datos LUT pendientes: ' f];
        elseif valid
            actual=size(val); actual(end+1:numel(dims))=1;
            if numel(actual)~=numel(dims) || any(actual~=dims)
                report.errors{end+1}=['Dimensiones LUT incompatibles con ejes: ' f];
            end
        end
    end
    if isfield(p,'BR_FORCE_FP') && ~isempty(p.BR_FORCE_FP) && ...
            (p.BR_FORCE_FP(1)>0 || p.BR_FORCE_FP(end)<2)
        report.errors{end+1}='BR_FORCE_FP debe cubrir la fraccion polar [0,2].';
    end
    if isfield(p,'BR_FORCE_PHASE') && ~isempty(p.BR_FORCE_PHASE) && ...
            (p.BR_FORCE_PHASE(1)>0 || p.BR_FORCE_PHASE(end)<2*pi)
        report.errors{end+1}='BR_FORCE_PHASE debe cubrir fase en radianes [0,2*pi].';
    end
end
if isfield(p,'Ts_corriente') && ~isempty(p.Ts_corriente) && isfinite(p.Ts_corriente)
    if p.Ts_corriente<=0, report.errors{end+1}='Ts_corriente debe ser positivo.'; end
end
if ~isfield(cfg.model,'stop_time') || isempty(cfg.model.stop_time) || ...
        ~isfinite(cfg.model.stop_time) || cfg.model.stop_time<=0
    report.errors{end+1}='model.stop_time debe ser finito positivo.';
end
if ~isfield(cfg.limits,'voltage_dq') || ~isfinite(cfg.limits.voltage_dq) || cfg.limits.voltage_dq<=0
    report.errors{end+1}='limits.voltage_dq debe ser positivo y conocido.';
end
if ~isfield(cfg.model,'prepared_path') || exist(cfg.model.prepared_path,'file')~=2
    report.errors{end+1}='Falta copia instrumentada: ejecuta br_preparar_modelo(cfg).';
else
    load_system(cfg.model.prepared_path); mdl=cfg.model.name;
    if ~strcmp(get_param(mdl,'FileName'),cfg.model.prepared_path)
        report.errors{end+1}='Hay otro modelo con el mismo nombre cargado desde otra ruta.';
    end
    ud=get_param(mdl,'UserData');
    if ~isstruct(ud) || ~isfield(ud,'BR_instrumented') || ~ud.BR_instrumented
        report.errors{end+1}='El modelo no contiene la instrumentacion BR.';
    end
    if ~isstruct(ud) || ~isfield(ud,'instr_config') || ...
            ~isequaln(ud.instr_config,localInstrumentation(cfg.model))
        report.errors{end+1}=['La configuracion de instrumentacion no coincide con la copia. ' ...
            'Prepara una nueva copia al cambiar discrecion, tracking, filtros/fallos o LUT.'];
    end
    if isfield(cfg.model,'fast_restart') && cfg.model.fast_restart
        report.errors{end+1}=['FastRestart no implementado en este adaptador; mantener false. ' ...
            'No reutilizar compilacion con cambios estructurales sin validarlos.'];
    end
    for cb={'InitFcn','StartFcn','PreLoadFcn','PostLoadFcn'}
        if ~isempty(strtrim(get_param(mdl,cb{1})))
            report.errors{end+1}=['Callback no controlado: ' cb{1}];
        end
    end
    % Cualquier variable de incertidumbre debe aparecer en los bloques o
    % alimentar un coeficiente derivado por br_simular.
    expr={}; blocks=find_system(mdl,'LookUnderMasks','all','FollowLinks','on','Type','block');
    for j=1:numel(blocks)
        dp=get_param(blocks{j},'DialogParameters'); if isempty(dp), continue; end
        fs=fieldnames(dp);
        for q=1:numel(fs)
            try, v=get_param(blocks{j},fs{q}); catch, continue; end
            if ischar(v), expr{end+1}=v; end %#ok<AGROW>
        end
    end
    text=strjoin(expr,newline);
    derived={'eps_sick','fc_iir_sick','N_fir_sick'};
    sets={};
    if isfield(cfg,'uncertainty'), sets{end+1}=cfg.uncertainty; end
    if isfield(cfg,'stress') && isfield(cfg.stress,'ranges'), sets{end+1}=cfg.stress.ranges; end
    for z=1:numel(sets)
        set=sets{z};
        for j=1:numel(set)
            if isfield(set(j),'enabled') && ~set(j).enabled, continue; end
            binding=set(j).binding;
            used=any(strcmp(binding,derived)) || ~isempty(regexp(text, ...
                ['(?<![A-Za-z0-9_])' regexptranslate('escape',binding) '(?![A-Za-z0-9_])'],'once'));
            if ~used
                report.errors{end+1}=['Incertidumbre sin bloque efectivo: ' binding]; %#ok<AGROW>
            else
                report.bindings{end+1}=binding; %#ok<AGROW>
            end
        end
    end
    if isfield(cfg.model,'connect_measured') && ~cfg.model.connect_measured
        report.errors{end+1}='Los ensayos de sensores requieren connect_measured=true.';
    end
    % Las dos LUT del adjunto eran ejemplos. Este detector evita declarar
    % listo un modelo todavia sin reemplazar, incluso con bandera ready.
    lut=find_system(mdl,'LookUnderMasks','all','BlockType','Lookup_n-D');
    for j=1:numel(lut)
        tab=get_param(lut{j},'Table');
        if contains(tab,'[4 5 6;16 19 20;10 18 23]')
            report.errors{end+1}='La LUT de fuerza conserva los datos de demostracion.';
        end
    end
    % Logging debe estar habilitado, sin decimacion de señales de limites.
    must={'BR_x','BR_v','BR_iabc','BR_vdq_pre','BR_vdq_apl'}; found={};
    for j=1:numel(blocks)
        ph=get_param(blocks{j},'PortHandles');
        for h=reshape(ph.Outport,1,[])
            if strcmp(get_param(h,'DataLogging'),'on')
                found{end+1}=get_param(h,'DataLoggingName'); %#ok<AGROW>
            end
        end
    end
    for j=1:numel(must)
        if ~any(strcmp(found,must{j})), report.errors{end+1}=['Falta registro: ' must{j}]; end
    end
end
report.warnings{end+1}='Angulo ideal + sesgo y planta sin inversor: robustez condicionada al modelo.';
report.warnings{end+1}='No usar ratings 150/200 A del sensor como limites del motor/inversor.';
report.ready=isempty(report.errors);
if strict && ~report.ready
    error('BR:NotReady','Modelo no preparado:\n- %s',strjoin(report.errors,'\n- '));
end
end

function a=localInstrumentation(model)
a=struct('discretize',localOpt(model,'discretize',false), ...
    'stop_at_exit',localOpt(model,'stop_at_exit',true), ...
    'antiwindup',localOpt(model,'antiwindup',false), ...
    'connect_measured',localOpt(model,'connect_measured',true), ...
    'parameterize_luts',localOpt(model,'parameterize_luts',false), ...
    'fault_max_samples',localOpt(model,'fault_max_samples',4096), ...
    'tracking_multiplier',localOpt(model,'tracking_multiplier',1), ...
    'extra_prepare','');
if isfield(model,'extra_prepare') && ~isempty(model.extra_prepare)
    a.extra_prepare=func2str(model.extra_prepare);
end
end
function value=localOpt(s,f,default)
if isfield(s,f), value=s.(f); else, value=default; end
end
