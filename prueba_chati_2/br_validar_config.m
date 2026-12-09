function issues=br_validar_config(cfg,strict)
%BR_VALIDAR_CONFIG Lista completa de pendientes; no lanza planta.
if nargin<2,strict=false;end
issues={};
counts={'search.candidates','search.keep_nominal','search.training','search.finalists',...
    'search.validation','search.local_refine','mc.n','stress.n','stress.on_finalists',...
    'stress.adversarial_budget','execution.max_simulations'};
for j=1:numel(counts)
    zz=strsplit(counts{j},'.');value=cfg.(zz{1}).(zz{2});
    if ~isscalar(value)||~isfinite(value)||value<0||value~=fix(value)
        issues{end+1}=['Presupuesto entero no negativo requerido: ' counts{j}]; %#ok<AGROW>
    end
end
if cfg.search.candidates<1||cfg.search.keep_nominal<1||cfg.search.finalists<1||cfg.search.validation<1
    issues{end+1}='Candidatos, shortlist, finalistas y validacion deben ser positivos.';
end
if cfg.search.ensure_filter_coverage&&cfg.search.keep_nominal<numel(cfg.filters.modes)
    issues{end+1}='keep_nominal debe cubrir todos los filtros cuando ensure_filter_coverage=true.';
end
if ~ismember(lower(cfg.sampling.training_method),{'lhs','iid'})
    issues{end+1}='training_method debe ser lhs o iid.';
end
if ~isscalar(cfg.mc.confidence)||~isfinite(cfg.mc.confidence)||cfg.mc.confidence<=0||cfg.mc.confidence>=1||...
        ~isscalar(cfg.mc.failure_target)||~isfinite(cfg.mc.failure_target)||cfg.mc.failure_target<=0||cfg.mc.failure_target>=1
    issues{end+1}='mc.confidence y failure_target deben estar en (0,1).';
end
need={'eval.length','eval.v_target','eval.speed_band_abs','eval.settle_hold',...
    'limits.current_peak','limits.voltage_dq','cost.scales.v','cost.scales.i','cost.scales.u'};
for j=1:numel(need)
    z=cfg; f=strsplit(need{j},'.');
    for k=1:numel(f),z=z.(f{k});end
    if isempty(z)||any(~isfinite(z(:))),issues{end+1}=['Rellenar cfg.' need{j}];end %#ok<AGROW>
end
if numel(cfg.gains.theory)~=6||any(~isfinite(cfg.gains.theory))
    issues{end+1}='Rellenar las seis cfg.gains.theory en el orden documentado.';
end
if ~any([cfg.uncertainty.enabled])&&~cfg.sampling.allow_nominal_only
    issues{end+1}='Habilitar rangos operativos o marcar allow_nominal_only (no sera robustez).';
end
if strcmp(cfg.execution.mode,'simulink')
    if ~cfg.model.ready_confirmed
        issues{end+1}='Sustituir LUT demo y revisar planta; despues model.ready_confirmed=true.';
    end
    mandatory={'Resistencia','INDUC','m','v0','V_REF','airgap',...
        'BR_IQ_MIN','BR_IQ_MAX','V_ADC_min','V_ADC_max','Ts_corriente',...
        'paso_cuantizacion_I','N_retardo_corriente'};
    for j=1:numel(mandatory)
        f=mandatory{j};
        if ~isfield(cfg.model.parameters,f)||isempty(cfg.model.parameters.(f))||any(~isfinite(cfg.model.parameters.(f)))
            issues{end+1}=['Rellenar model.parameters.' f]; %#ok<AGROW>
        end
    end
    if ~isfield(cfg.model.parameters,'BR_GEOMETRY_DENOMINATOR')||...
            ~isfinite(cfg.model.parameters.BR_GEOMETRY_DENOMINATOR)||cfg.model.parameters.BR_GEOMETRY_DENOMINATOR<=0
        issues{end+1}='Rellenar BR_GEOMETRY_DENOMINATOR positivo y confirmar significado geometrico.';
    end
    if cfg.model.parameterize_luts
        fields={'BR_FORCE_TABLE','BR_FORCE_FP','BR_FORCE_I','BR_FORCE_PHASE','BR_DRAG_TABLE','BR_DRAG_V','BR_DRAG_GAP'};
        for j=1:numel(fields)
            f=fields{j};
            val=[];if isfield(cfg.model.parameters,f),val=cfg.model.parameters.(f);end
            if isempty(val)||any(~isfinite(val(:)))
                issues{end+1}=['Cargar datos reales: model.parameters.' f]; %#ok<AGROW>
            end
        end
    end
    if ~isfinite(cfg.model.stop_time)||cfg.model.stop_time<=0,issues{end+1}='Rellenar model.stop_time positivo.';end
    if ~isfinite(cfg.model.max_step)||cfg.model.max_step<=0,issues{end+1}='Rellenar model.max_step positivo.';end
    if isfinite(cfg.eval.v_target)&&isfinite(cfg.model.parameters.V_REF)&&cfg.eval.v_target~=cfg.model.parameters.V_REF
        issues{end+1}='eval.v_target y model.parameters.V_REF difieren: unificar objetivo fijo.';
    end
end
if all(isfinite(cfg.gains.theory))
    try,br_candidatos(cfg,cfg.search.candidates,cfg.seed);catch ME,issues{end+1}=ME.message;end
end
try
    br_escenarios(cfg,'nominal',1,cfg.seed+1);
    br_escenarios(cfg,'screening',max(cfg.search.training,2*sum([cfg.uncertainty.enabled])+3),cfg.seed+2);
    if cfg.stress.enabled
        br_escenarios(cfg,'stress',max(cfg.stress.n,2*sum([cfg.stress.ranges.enabled])+4+sum([cfg.stress.faults.enabled])),cfg.seed+3);
    end
catch ME,issues{end+1}=ME.message;
end
sets={cfg.uncertainty,cfg.stress.ranges};
for z=1:2
    set=sets{z};
    for j=1:numel(set)
        if set(j).enabled&&any(strcmp(set(j).binding,[cfg.gains.names {cfg.filters.variable}]))
            issues{end+1}=['No usar una decision de control como incertidumbre: ' set(j).binding]; %#ok<AGROW>
        end
    end
end
if cfg.mc.n>0 && ~cfg.sampling.distribution_confirmed
    issues{end+1}='Definir distribuciones; sampling.distribution_confirmed=true o mc.n=0.';
end
if cfg.stress.enabled && ~any([cfg.stress.ranges.enabled]) && ~any([cfg.stress.faults.enabled])
    issues{end+1}='Configurar rangos/fallos graves o stress.enabled=false para primera campana.';
end
if cfg.search.keep_nominal>cfg.search.candidates||cfg.search.finalists>cfg.search.keep_nominal
    issues{end+1}='Se requiere finalists <= keep_nominal <= candidates.';
end
if ~isempty(cfg.sampling.correlation)&&any(any(abs(cfg.sampling.correlation-eye(size(cfg.sampling.correlation)))>1e-12))
    if ~strcmp(cfg.sampling.training_method,'iid')
        issues{end+1}='Con correlacion use sampling.training_method=IID; LHS correlacionado no implementado.';
    end
end
if ~isempty(issues)
    fprintf('\nPENDIENTES (%d):\n',numel(issues));
    for j=1:numel(issues),fprintf(' - %s\n',issues{j});end
    if strict,error('br:pending','Hay datos/configuraciones pendientes; no se lanza ninguna simulacion.');end
end
end
