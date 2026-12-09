function S = br_escenarios(cfg, kind, n, seed)
%BR_ESCENARIOS Incertidumbres nominales, probabilisticas y fallos acumulados.
% S = br_escenarios(cfg,'nominal',1,seed)
% S = br_escenarios(cfg,'screening',n,seed)  extremos dirigidos + LHS
% S = br_escenarios(cfg,'lhs',n,seed)        cobertura del dominio
% S = br_escenarios(cfg,'iid',n,seed)        validacion probabilistica aparte
% S = br_escenarios(cfg,'stress',n,seed)     rangos graves + fallos acumulados
%
% Cada fila contiene values (variables del modelo), latent (cuantiles),
% seed (ruido identico al comparar ganancias) y fault (lista de fallos).
% No identifica un peor caso por elegir todos los parametros altos/bajos:
% son candidatos a evaluar. La dinamica determina cuales son perjudiciales.
%
% cfg.uncertainty: name,binding,nominal,lower,upper,distribution,sigma,
%                  enabled,integer. nominal es la moda de triangular y la
%                  media ANTES de truncar de truncnormal.
% cfg.sampling.correlation: correlacion GAUSSIANA LATENTE, no Pearson final.
%   Solo se aplica en IID. LHS con correlacion no identidad se rechaza.
% cfg.sampling.accept: [] o @(values) condicion_de_admisibilidad.
%   IID se condiciona por rechazo a esa region; sigue siendo IID bajo esa
%   distribucion condicionada. En LHS/extremos una fila inadmisible genera
%   error para no eliminarla silenciosamente ni prometer un LHS inexistente.
% cfg.sampling.max_attempts: presupuesto de propuestas IID (opcional).
% cfg.stress.ranges: mismo formato que uncertainty; puede estar vacio.
% cfg.stress.faults: name,enabled,channel,type,start,duration,magnitude,factor.
%   channel=current/speed; type=bias/scale/stuck/dropout/delay.
%   Magnitud: A para current, m/s para speed, segundos para delay.
%   dropout impone magnitude; stuck congela la lectura; factor escala.
%   Un evento por canal/tipo; pueden acumularse tipos distintos.
% Los casos stress son dirigidos: sus frecuencias NO estiman probabilidades.

if nargin < 4, seed = 1; end
kind = lower(char(kind));
if ~ismember(kind,{'nominal','screening','lhs','iid','stress'})
    error('BR:Scenario:Kind','Tipo de escenario desconocido: %s.',kind);
end
validateattributes(n,{'numeric'},{'real','scalar','finite','integer','positive'});
validateattributes(seed,{'numeric'},{'real','scalar','finite','integer','nonnegative','<=',2^32-1});
raw = struct([]);
if isfield(cfg,'uncertainty'), raw = cfg.uncertainty; end
F = localFaults(struct([]));
if strcmp(kind,'stress') && isfield(cfg,'stress')
    if isfield(cfg.stress,'ranges'), raw = cfg.stress.ranges; end
    if isfield(cfg.stress,'faults'), F = localFaults(cfg.stress.faults); end
end
P = localParameters(raw);
d = numel(P);
q0 = zeros(1,d);
for j = 1:d, q0(j) = localNominalQuantile(P(j)); end
emptyF = localFaults(struct([]));
proto = struct('id','','kind',kind,'values',struct(),'latent',zeros(1,d), ...
    'seed',0,'fault',emptyF);
accept = [];
if isfield(cfg,'sampling') && isfield(cfg.sampling,'accept')
    accept = cfg.sampling.accept;
    if ~isempty(accept) && ~isa(accept,'function_handle')
        error('BR:Scenario:Accept','sampling.accept debe ser [] o function_handle.');
    end
end

if strcmp(kind,'nominal')
    S = localBuild(q0,proto,P,seed,1,'nominal',emptyF);
    localRequireAdmissible(S,accept);
    return
end
if ismember(kind,{'lhs','iid'})
    R = localCorrelation(cfg,d);
    if strcmp(kind,'lhs') && any(any(abs(R-eye(d)) > 1e-12))
        error('BR:Scenario:CorrelatedLHS', ...
            'LHS correlacionado no implementado: use IID con copula o LHS independiente.');
    end
    S = repmat(proto,n,1);
    if strcmp(kind,'lhs')
        U = br_muestrear(n,d,'lhs',seed);
        for i = 1:n
            S(i) = localBuild(U(i,:),proto,P,seed,i,sprintf('lhs_%04d',i),emptyF);
            localRequireAdmissible(S(i),accept);
        end
    else
        maxAttempts = max(100*n,1000);
        if isfield(cfg,'sampling') && isfield(cfg.sampling,'max_attempts') && ...
                ~isempty(cfg.sampling.max_attempts)
            maxAttempts = cfg.sampling.max_attempts;
        end
        validateattributes(maxAttempts,{'numeric'},{'scalar','finite','integer','>=',n});
        got = 0; attempts = 0; batch = 0;
        while got < n && attempts < maxAttempts
            batch = batch+1;
            nb = min(max(n-got,32),maxAttempts-attempts);
            U = br_muestrear(nb,d,'iid',localSeed(seed,batch-1));
            U = localCopula(U,R);
            for k = 1:nb
                attempts = attempts+1;
                trial = localBuild(U(k,:),proto,P,seed,got+1, ...
                    sprintf('iid_%04d',got+1),emptyF);
                if localAllowed(trial.values,accept)
                    got = got+1; S(got) = trial;
                    if got == n, break; end
                end
            end
        end
        if got < n
            error('BR:Scenario:RejectionBudget', ...
                'Solo %d/%d IID admisibles tras %d propuestas. Revise rangos/accept.',got,n,attempts);
        end
    end
    return
end

% Experimentos dirigidos. q0 y los extremos se expresan en cuantiles;
% no se aplica la copula ni se les atribuye probabilidad.
U = q0; labels = {'nominal'}; faults = {emptyF};
if strcmp(kind,'stress') && ~isempty(F)
    U = [U;q0]; labels{end+1} = 'fallos_acumulados'; faults{end+1} = F;
    if numel(F) > 1
        for k = 1:numel(F)
            U = [U;q0]; labels{end+1} = ['fallo_' F(k).name]; faults{end+1} = F(k);
        end
    end
end
for j = 1:d
    if P(j).lower == P(j).upper, continue; end
    for side = 0:1
        q = q0; q(j) = side;
        U(end+1,:) = q;
        labels{end+1} = sprintf('%s_extremo_%d',P(j).name,side); %#ok<AGROW>
        faults{end+1} = F; %#ok<AGROW>
    end
end
% No duplicar esquinas que ya coinciden con un extremo unidimensional.
if d > 0
    for side = 0:1
        q = repmat(side,1,d);
        if ~any(all(abs(U-q) < 1e-14,2))
            U(end+1,:) = q;
            labels{end+1} = sprintf('todos_extremo_%d',side); %#ok<AGROW>
            faults{end+1} = F; %#ok<AGROW>
        end
    end
end
mandatory = size(U,1);
if n < mandatory
    error('BR:Scenario:Budget','%s requiere al menos %d casos; n=%d.',kind,mandatory,n);
end
additional = br_muestrear(n-mandatory,d,'lhs',localSeed(seed,17));
U = [U;additional];
for i = mandatory+1:n
    labels{i} = sprintf('combinado_%04d',i-mandatory);
    faults{i} = F;
end
S = repmat(proto,n,1);
for i = 1:n
    S(i) = localBuild(U(i,:),proto,P,seed,i,[kind '_' labels{i}],faults{i});
    localRequireAdmissible(S(i),accept);
end
end

function P = localParameters(raw)
proto = struct('name','','binding','','nominal',0,'lower',0,'upper',0, ...
    'distribution','uniform','sigma',NaN,'integer',false);
P = repmat(proto,0,1);
if ~isstruct(raw), error('BR:Scenario:Parameters','uncertainty/ranges debe ser struct array.'); end
for j = 1:numel(raw)
    if isfield(raw(j),'enabled') && ~raw(j).enabled, continue; end
    p = proto;
    fields = {'name','binding','nominal','lower','upper'};
    for k = 1:numel(fields)
        if ~isfield(raw(j),fields{k})
            error('BR:Scenario:MissingParameter','Falta %s en incertidumbre %d.',fields{k},j);
        end
        p.(fields{k}) = raw(j).(fields{k});
    end
    p.name = char(p.name); p.binding = char(p.binding);
    if isempty(p.name) || ~isvarname(p.binding)
        error('BR:Scenario:Binding','Nombre/binding invalido en parametro %d.',j);
    end
    if ~isscalar(p.nominal) || ~isscalar(p.lower) || ~isscalar(p.upper) || ...
            ~isreal([p.nominal p.lower p.upper]) || any(~isfinite([p.nominal p.lower p.upper])) || ...
            p.lower > p.nominal || p.nominal > p.upper
        error('BR:Scenario:Range','Rango finito lower <= nominal <= upper requerido: %s.',p.name);
    end
    if isfield(raw(j),'distribution'), p.distribution = lower(char(raw(j).distribution)); end
    if ~ismember(p.distribution,{'uniform','triangular','truncnormal'})
        error('BR:Scenario:Distribution','Distribucion desconocida para %s.',p.name);
    end
    if isfield(raw(j),'sigma'), p.sigma = raw(j).sigma; end
    if strcmp(p.distribution,'truncnormal')
        validateattributes(p.sigma,{'numeric'},{'real','scalar','finite','positive'});
    end
    if isfield(raw(j),'integer'), p.integer = logical(raw(j).integer); end
    if ~isscalar(p.integer) || (p.integer && any([p.lower p.nominal p.upper] ~= round([p.lower p.nominal p.upper])))
        error('BR:Scenario:Integer','Limites y nominal enteros requeridos: %s.',p.name);
    end
    if any(strcmp({P.binding},p.binding)) || any(strcmp({P.name},p.name))
        error('BR:Scenario:Duplicate','Binding/nombre duplicado: %s.',p.name);
    end
    P(end+1,1) = p; %#ok<AGROW>
end
end

function q = localNominalQuantile(p)
if p.lower == p.upper, q = 0.5; return; end
switch p.distribution
    case {'uniform','triangular'}
        q = (p.nominal-p.lower)/(p.upper-p.lower);
        if p.integer && strcmp(p.distribution,'uniform')
            q = (p.nominal-p.lower+0.5)/(p.upper-p.lower+1);
        end
    case 'truncnormal'
        a = localPhi((p.lower-p.nominal)/p.sigma);
        b = localPhi((p.upper-p.nominal)/p.sigma);
        if b <= a, error('BR:Scenario:Truncation','Truncamiento no resoluble: %s.',p.name); end
        q = (0.5-a)/(b-a);
end
q = min(1,max(0,q));
end

function x = localTransform(u,p)
if p.lower == p.upper, x = p.nominal; return; end
if u <= 0, x = p.lower; return; end
if u >= 1, x = p.upper; return; end
switch p.distribution
    case 'uniform'
        if p.integer
            x = p.lower+floor(u*(p.upper-p.lower+1));
        else
            x = p.lower+u*(p.upper-p.lower);
        end
    case 'triangular'
        c = (p.nominal-p.lower)/(p.upper-p.lower);
        if u < c
            x = p.lower+sqrt(u*(p.upper-p.lower)*(p.nominal-p.lower));
        else
            x = p.upper-sqrt((1-u)*(p.upper-p.lower)*(p.upper-p.nominal));
        end
    case 'truncnormal'
        a = localPhi((p.lower-p.nominal)/p.sigma);
        b = localPhi((p.upper-p.nominal)/p.sigma);
        z = min(1-eps,max(eps,a+u*(b-a)));
        x = p.nominal+p.sigma*sqrt(2)*erfinv(2*z-1);
        % Solo protege del redondeo numerico, no admite rangos invalidos.
        x = min(p.upper,max(p.lower,x));
end
if p.integer, x = min(p.upper,max(p.lower,round(x))); end
end

function s = localBuild(q,proto,P,seed,i,label,faults)
s = proto; s.id = label; s.latent = q; s.seed = localSeed(seed,i);
for j = 1:numel(P)
    if q(j) == localNominalQuantile(P(j))
        s.values.(P(j).binding) = P(j).nominal;
    else
        s.values.(P(j).binding) = localTransform(q(j),P(j));
    end
end
s.fault = faults;
end

function y = localPhi(x)
y = 0.5*(1+erf(x/sqrt(2)));
end

function R = localCorrelation(cfg,d)
R = eye(d);
if isfield(cfg,'sampling') && isfield(cfg.sampling,'correlation') && ~isempty(cfg.sampling.correlation)
    R = cfg.sampling.correlation;
elseif isfield(cfg,'uncertainty_correlation') && ~isempty(cfg.uncertainty_correlation)
    R = cfg.uncertainty_correlation;
end
if ~isequal(size(R),[d,d]) || ~isreal(R) || any(~isfinite(R(:))) || ...
        any(abs(diag(R)-1) > 1e-10) || any(any(abs(R-R.') > 1e-10))
    error('BR:Scenario:Correlation','Correlacion latente debe ser simetrica, dxd y diagonal 1.');
end
if d > 0
    [~,p] = chol(R);
    if p ~= 0, error('BR:Scenario:Correlation','La correlacion latente debe ser definida positiva.'); end
end
end

function U = localCopula(U,R)
if isempty(R), return; end
Z = sqrt(2)*erfinv(2*min(1-eps,max(eps,U))-1);
L = chol(R,'lower');
U = localPhi(Z*L.');
end

function yes = localAllowed(values,accept)
yes = true;
if isempty(accept), return; end
yes = accept(values);
if ~isscalar(yes) || ~isreal(yes) || ~isfinite(double(yes)) || ~ismember(yes,[false true])
    error('BR:Scenario:AcceptOutput','sampling.accept debe devolver un logico escalar.');
end
yes = logical(yes);
end

function localRequireAdmissible(s,accept)
if ~localAllowed(s.values,accept)
    error('BR:Scenario:Inadmissible', ...
        'Escenario %s inadmisible. Revise limites o use IID condicionado; no se elimina silenciosamente.',s.id);
end
end

function s = localSeed(seed,i)
s = mod(double(seed)+104729*double(i),2^32-1);
end

function F = localFaults(raw)
proto = struct('name','','enabled',true,'channel','','type','','start',0, ...
    'duration',0,'magnitude',0,'factor',1);
F = repmat(proto,0,1);
if ~isstruct(raw), error('BR:Scenario:Faults','stress.faults debe ser struct array.'); end
for j = 1:numel(raw)
    if isfield(raw(j),'enabled') && ~raw(j).enabled, continue; end
    f = proto;
    required = {'name','channel','type','start','duration'};
    for k = 1:numel(required)
        if ~isfield(raw(j),required{k})
            error('BR:Scenario:FaultField','Falta campo %s en fallo %d.',required{k},j);
        end
        f.(required{k}) = raw(j).(required{k});
    end
    f.name = char(f.name); f.channel = lower(char(f.channel)); f.type = lower(char(f.type));
    if isempty(f.name) || ~ismember(f.channel,{'current','speed'}) || ...
            ~ismember(f.type,{'dropout','stuck','bias','scale','delay'})
        error('BR:Scenario:FaultType','Nombre/canal/tipo de fallo invalido.');
    end
    validateattributes(f.start,{'numeric'},{'real','scalar','finite','nonnegative'});
    validateattributes(f.duration,{'numeric'},{'real','scalar','finite','positive'});
    if isfield(raw(j),'magnitude'), f.magnitude = raw(j).magnitude; end
    if isfield(raw(j),'factor'), f.factor = raw(j).factor; end
    if ismember(f.type,{'bias','dropout','delay'}) && ~isfield(raw(j),'magnitude')
        error('BR:Scenario:FaultMagnitude','Indique magnitude para fallo %s.',f.name);
    end
    if strcmp(f.type,'scale') && ~isfield(raw(j),'factor')
        error('BR:Scenario:FaultFactor','Indique factor para fallo %s.',f.name);
    end
    if ~isnumeric(f.magnitude) || ~isreal(f.magnitude) || any(~isfinite(f.magnitude(:))) || ...
            ~isnumeric(f.factor) || ~isreal(f.factor) || any(~isfinite(f.factor(:)))
        error('BR:Scenario:FaultValue','Magnitud/factor no finito en fallo %s.',f.name);
    end
    nc = numel(f.magnitude);
    if nc ~= 1 && ~(strcmp(f.channel,'current') && nc == 3 && ~strcmp(f.type,'delay'))
        error('BR:Scenario:FaultShape','Magnitud debe ser escalar (o tres fases para corriente).');
    end
    nf = numel(f.factor);
    if nf ~= 1 && ~(strcmp(f.channel,'current') && nf == 3)
        error('BR:Scenario:FaultShape','Factor debe ser escalar (o tres fases para corriente).');
    end
    if strcmp(f.type,'delay') && f.magnitude < 0
        error('BR:Scenario:FaultDelay','Retardo negativo en fallo %s.',f.name);
    end
    for k = 1:numel(F)
        if strcmp(f.name,F(k).name) || ...
                (strcmp(f.channel,F(k).channel) && strcmp(f.type,F(k).type))
            error('BR:Scenario:FaultOverlap','Nombre repetido o mas de un evento por canal/tipo: %s.',f.name);
        end
    end
    F(end+1,1) = f; %#ok<AGROW>
end
end
