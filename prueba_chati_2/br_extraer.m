function [sig, info] = br_extraer(out, cfg)
% BR_EXTRAER Lee logsout SIN remuestreo global ni extrapolacion lineal.
% Solo senales declaradas const/ZOH en hold_to_end retienen el ultimo valor
% hasta el fin registrado de x; no se extienden corrientes fisicas continuas.
% sig.campo.t: segundos; sig.campo.y: N por numero de canales.
% Conserva timestamps duplicados (discontinuidades); br_evaluar conserva sus
% valores para limites y utiliza la convencion configurada al integrar.
logs = out.get('logsout');
assert(isa(logs,'Simulink.SimulationData.Dataset'), ...
    'BR:Logs','Se esperaba logsout de tipo Simulink.SimulationData.Dataset.');
names = cfg.logging.names;
fields = fieldnames(names);
sig = struct(); info = struct('duplicate_count',struct(),'missing',{{}}, ...
    'held_to_end',{{}});
available = logs.getElementNames();
for k = 1:numel(fields)
    key = fields{k}; name = names.(key);
    if isempty(name), continue; end
    indices = find(strcmp(available,name));
    if isempty(indices)
        info.missing{end+1} = key; %#ok<AGROW>
        continue
    end
    assert(numel(indices)==1,'BR:DuplicateLog', ...
        'El nombre de logging %s aparece mas de una vez.',name);
    item = logs.getElement(indices(1)); values = item.Values;
    assert(isa(values,'timeseries'),'BR:LogType', ...
        '%s debe contener timeseries, no bus ni estructura.',name);
    t = double(values.Time(:));
    dat = double(values.Data);
    % timeseries puede almacenar N x M, N x 1 x M o M x 1 x N.
    % Respetar IsTimeFirst en vez de adivinar por dimensiones iguales.
    if numel(t)==1
        y = reshape(dat,1,[]);
    else
        if ~values.IsTimeFirst
            nd=ndims(dat);
            assert(size(dat,nd)==numel(t),'BR:LogShape', ...
                'Dimension temporal final inesperada en %s.',name);
            dat=permute(dat,[nd 1:nd-1]);
        end
        assert(size(dat,1)==numel(t),'BR:LogShape', ...
            'Dimension temporal inesperada en %s.',name);
        y = reshape(dat,numel(t),[]);
    end
    assert(~isempty(t) && all(isfinite(t)) && all(diff(t)>=0), ...
        'BR:LogTime','Tiempos invalidos o decrecientes en %s.',name);
    sig.(key) = struct('t',t,'y',y);
    info.duplicate_count.(key) = sum(diff(t)==0);
end
% Un Constant puede registrar solo t=0; un ZOH mantiene su ultima salida
% aunque no haya un nuevo tick antes del evento StopSimulation. Extender la
% representacion de ESA retencion conocida no genera una nueva medicion.
if isfield(sig,'x') && ~isempty(sig.x.t)
    finalTime=sig.x.t(end);
    holdFields={};
    if isfield(cfg.logging,'hold_to_end'), holdFields=cfg.logging.hold_to_end; end
    if isfield(cfg.model,'discretize') && cfg.model.discretize
        holdFields=unique([reshape(holdFields,1,[]) {'vdq_pre','vdq_apl','iqref'}],'stable');
    end
    assert(~any(strcmp(holdFields,'iabc')),'BR:HoldContinuous', ...
        'No extender iabc real mediante retencion artificial.');
    for k=1:numel(holdFields)
        key=holdFields{k};
        if ~isfield(sig,key) || isempty(sig.(key).t), continue; end
        item=sig.(key);
        if item.t(end)<finalTime
            item.t(end+1,1)=finalTime;
            item.y(end+1,:)=item.y(end,:);
            sig.(key)=item;
            info.held_to_end{end+1}=key; %#ok<AGROW>
        end
    end
end
end
