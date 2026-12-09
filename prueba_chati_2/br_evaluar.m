function r = br_evaluar(sig,cfg,K)
%BR_EVALUAR Coste y restricciones de una simulacion COMPLETA del booster.
% r = br_evaluar(sig,cfg,K)
%
% Cada senal es struct('t',ti(:),'y',Yi), con una fila por instante.
% Obligatorias: x [m], v [m/s], iabc [A,Nx3], vdq_apl [V,Nx2],
% vdq_pre [V,Nx2]. Las corrientes y velocidad para evaluar prestaciones
% deben proceder de la planta real simulada, no de sensores con errores.
% id/iq, cuando se usen, deben referirse al angulo real para evaluacion.
% Opcionales: vref, id/iq/idref/iqref, a [m/s^2], f [N], vmed,
% theta_error [rad]. Una referencia opcional constante puede registrarse
% con dos muestras (inicio/fin); no se permite extrapolar datos.
%
% Inicio: primer cruce de cfg.eval.x_start. Fin: primer cruce de
% x_start+length. Se interpola la posicion linealmente en estos eventos.
% Una corrida que no recorre todo el tramo no recibe un coste util.
% La llegada a velocidad es el INICIO de una permanencia en banda,
% confirmada por settle_hold. Por defecto permanece hasta el fin.
% El inicio debe preceder al primer cruce de deadline_fraction*length.
% La confirmacion del dwell puede terminar despues de ese punto.
%
% Los picos se calculan con todas las muestras originales de cada canal
% dentro del tramo, incluidas sus fronteras; no se rebaja su frecuencia a
% la del sensor de velocidad. El coste usa cuadratura de Gauss de orden 2
% sobre la union de nodos, exacta para errores cuadraticos entre tramos
% afines/constantes. Respeta interpolacion 'linear' o 'previous'.
% Esto caracteriza trazas registradas: no prueba estabilidad matematica
% ni detecta picos que el solver/registro no haya capturado.
%
% r.cost: puntuacion de prestaciones, NO incorpora restricciones duras.
% r.feasible: todas las restricciones cumplen. No ordenar solo por coste.
% r.valid=false y cost=Inf: datos incompletos/no finitos/configuracion mala.
% r.violation_score: suma de excesos relativos para ordenar inviables.
% cfg.cost.weights.slew penaliza variacion total ||Delta u_dq||/u_escala,
% no una derivada cuadratica que dependa artificialmente de la malla.

r = blankResult();
try
    [c, w, K, K0, lo, hi] = checkConfig(cfg,K);
catch ME
    r.status='configuracion_invalida'; r.reasons={ME.message}; return
end
try
    required={'x','v','iabc','vdq_apl','vdq_pre'};
    dims=[1 1 3 2 2];
    for n=1:numel(required)
        f=required{n}; requireField(sig,f);
        sig.(f)=checkSignal(sig.(f),f,dims(n));
    end
    optional={'vref','id','iq','idref','iqref','a','f','vmed','theta_error'};
    for n=1:numel(optional)
        f=optional{n};
        if isfield(sig,f) && ~isempty(sig.(f))
            sig.(f)=checkSignal(sig.(f),f,1);
        end
    end
    if w.id>0
        requireField(sig,'id'); requireField(sig,'idref');
    end
    if w.iq>0
        requireField(sig,'iq'); requireField(sig,'iqref');
    end
    if isfinite(c.acceleration), requireField(sig,'a'); end
    xs=sig.x;
    tolx=64*eps(max([1,abs(c.x_start),abs(c.x_start+c.length)]));
    if xs.y(1)>c.x_start+tolx
        error('br:missingStart','El registro empieza despues del inicio del tramo.');
    end
    t0=forwardCrossing(xs,c.x_start,tolx);
    if ~isfinite(t0)
        error('br:missingStart','No se ha alcanzado el inicio del tramo.');
    end
    t1=forwardCrossing(xs,c.x_start+c.length,tolx,t0);
    complete=isfinite(t1);
    if ~complete
        t1=xs.t(end);
        r.reasons={'No se ha alcanzado el final del booster en el tiempo simulado.'};
        r.violations.incomplete=1;
    end
    if t1<=t0, error('br:interval','Intervalo de evaluacion no positivo.'); end
    td=forwardCrossing(xs,c.x_start+c.deadline_fraction*c.length,tolx,t0);
    active=required;
    if isfield(sig,'vref') && ~isempty(sig.vref), active{end+1}='vref'; end
    if w.id>0, active=[active {'id','idref'}]; end
    if w.iq>0, active=[active {'iq','iqref'}]; end
    if isfinite(c.acceleration), active{end+1}='a'; end
    for n=1:numel(active), cover(sig.(active{n}),t0,t1,active{n}); end
    T=t1-t0;
    r.metrics.t_start=t0; r.metrics.t_end=t1; r.metrics.duration=T;
    r.metrics.x_start=c.x_start; r.metrics.x_end=valueAt(xs,t1,'linear');
    r.metrics.complete=complete;
    r.metrics.deadline_t=td; r.metrics.deadline_x=c.x_start+c.deadline_fraction*c.length;
    r.metrics.speed_band=c.band;

    % Intervalos de permanencia en banda: deteccion exacta para el
    % interpolante elegido, incluyendo cruces dentro de cada intervalo.
    vm=method(cfg,'v');
    intervals=bandIntervals(sig.v,t0,t1,c.v_target-c.band,c.v_target+c.band,vm);
    allowed=[];
    for n=1:size(intervals,1)
        longEnough=intervals(n,2)-intervals(n,1)>=c.settle_hold-timeTol(t1);
        lastEnough=~c.hold_to_end || abs(intervals(n,2)-t1)<=timeTol(t1);
        if longEnough && lastEnough, allowed(end+1)=n; end %#ok<AGROW>
    end
    r.metrics.v_final=valueAt(sig.v,t1,vm);
    if isempty(allowed)
        tsettle=Inf;
        r.violations.speed_hold=1;
        r.reasons{end+1}='No hay permanencia suficiente en la banda de velocidad.';
    else
        tsettle=intervals(allowed(1),1);
    end
    r.metrics.t_acquire=tsettle;
    if isfinite(tsettle)
        xsettle=valueAt(sig.x,tsettle,'linear');
        r.metrics.x_acquire=xsettle;
        r.metrics.distance_fraction=(xsettle-c.x_start)/c.length;
        r.metrics.t_confirm=tsettle+c.settle_hold;
        excess=max(0,r.metrics.distance_fraction-c.deadline_fraction);
        r.violations.speed_deadline=excess;
        if tsettle>td+timeTol(t1)
            r.violations.speed_deadline=max(excess,eps);
            r.reasons{end+1}='La velocidad se alcanza despues de la fraccion de recorrido exigida.';
        end
    else
        r.violations.speed_deadline=1;
        r.metrics.distance_fraction=Inf;
    end
    if isfinite(c.time_limit) && T>c.time_limit
        r.violations.time=max(0,T/c.time_limit-1);
        r.reasons{end+1}='El recorrido tarda mas del tiempo permitido.';
    end

    % Picos: evaluar los datos originales, no un registro remuestreado.
    [~,I]=window(sig.iabc,t0,t1,method(cfg,'iabc'));
    [~,Ua]=window(sig.vdq_apl,t0,t1,method(cfg,'vdq_apl'));
    [~,Up]=window(sig.vdq_pre,t0,t1,method(cfg,'vdq_pre'));
    [~,V]=window(sig.v,t0,t1,vm);
    Ipk=max(abs(I),[],1); Uapk=max(sqrt(sum(Ua.^2,2)));
    Uppk=max(sqrt(sum(Up.^2,2))); vmax=max(V); vmin=min(V);
    r.metrics.current_peak=Ipk;
    r.metrics.voltage_applied_peak=Uapk; r.metrics.voltage_requested_peak=Uppk;
    r.metrics.v_max=vmax; r.metrics.v_min=vmin;
    r.metrics.current_margin=min((c.current_peak-Ipk)./c.current_peak);
    r.metrics.voltage_margin=(c.voltage_dq-Uapk)/c.voltage_dq;
    r.violations.current_peak=max(0,(Ipk-c.current_peak-c.itol)./c.current_peak);
    r.violations.voltage=max(0,(Uapk-c.voltage_dq-c.utol)/c.voltage_dq);
    if any(r.violations.current_peak>0), r.reasons{end+1}='Pico de corriente de fase excesivo.'; end
    if r.violations.voltage>0, r.reasons{end+1}='Modulo de tension dq aplicada excesivo.'; end
    if isfinite(c.overspeed)
        r.violations.overspeed=max(0,(vmax-c.overspeed)/max(abs(c.overspeed),cfg.cost.scales.v));
        if r.violations.overspeed>0, r.reasons{end+1}='Sobrevelocidad excesiva.'; end
    end
    if isfinite(c.acceleration)
        [~,A]=window(sig.a,t0,t1,method(cfg,'a'));
        amax=max(abs(A)); r.metrics.acceleration_peak=amax;
        r.violations.acceleration=max(0,amax/c.acceleration-1);
        if r.violations.acceleration>0, r.reasons{end+1}='Aceleracion absoluta excesiva.'; end
    end
    I2t=integralSquare(sig.iabc,t0,t1,method(cfg,'iabc'));
    Irms=sqrt(I2t/T);
    r.metrics.current_rms=Irms; r.metrics.current_i2t=I2t;
    for n=1:3
        if isfinite(c.current_rms(n))
            r.violations.current_rms(n)=max(0,Irms(n)/c.current_rms(n)-1);
        end
        if isfinite(c.current_i2t(n))
            r.violations.current_i2t(n)=max(0,I2t(n)/c.current_i2t(n)-1);
        end
    end
    if any(r.violations.current_rms>0), r.reasons{end+1}='Corriente RMS excesiva.'; end
    if any(r.violations.current_i2t>0), r.reasons{end+1}='Integral I2t excesiva.'; end
    ratios=ones(1,6); positive=K0>0; ratios(positive)=K(positive)./K0(positive);
    r.metrics.gain_factors=ratios;
    r.metrics.gain_distance=sqrt(mean(log(ratios).^2));
    r.violations.gains=max(0,lo-ratios)./lo+max(0,ratios-hi)./hi;
    r.violations.gains(~positive)=double(K(~positive)~=0);
    if any(r.violations.gains>0), r.reasons{end+1}='Ganancias fuera del intervalo permitido alrededor de la teoria.'; end

    % Costes adimensionales con escalas fijas entre candidatos/escenarios.
    sv=cfg.cost.scales.v; si=cfg.cost.scales.i; su=cfg.cost.scales.u;
    if isfield(sig,'vref') && ~isempty(sig.vref)
        ref=sig.vref; refmethod=method(cfg,'vref');
    else
        ref=struct('t',[t0;t1],'y',[c.v_target;c.v_target]); refmethod='linear';
    end
    r.components.speed=integralError(sig.v,ref,t0,t1,vm,refmethod)/(T*sv^2);
    r.components.terminal=((r.metrics.v_final-c.v_target)/sv)^2;
    r.metrics.speed_rmse=sqrt(r.components.speed)*sv;
    r.metrics.terminal_error=r.metrics.v_final-c.v_target;
    if w.id>0
        r.components.id=integralError(sig.id,sig.idref,t0,t1,method(cfg,'id'),method(cfg,'idref'))/(T*si^2);
    end
    if w.iq>0
        r.components.iq=integralError(sig.iq,sig.iqref,t0,t1,method(cfg,'iq'),method(cfg,'iqref'))/(T*si^2);
    end
    r.components.effort=sum(integralSquare(sig.vdq_apl,t0,t1,method(cfg,'vdq_apl')))/(T*su^2);
    r.components.slew=sum(sqrt(sum(diff(Ua,1,1).^2,2)))/su;
    r.components.gains=mean(log(ratios).^2);
    r.metrics.requested_overlimit_fraction=durationOverNorm(sig.vdq_pre,t0,t1,c.voltage_dq,method(cfg,'vdq_pre'))/T;
    if isfield(sig,'vmed') && ~isempty(sig.vmed)
        cover(sig.vmed,t0,t1,'vmed');
        r.metrics.speed_sensor_rmse=sqrt(integralError(sig.vmed,sig.v,t0,t1,method(cfg,'vmed'),vm)/T);
    end
    if isfield(sig,'theta_error') && ~isempty(sig.theta_error)
        cover(sig.theta_error,t0,t1,'theta_error');
        [~,te]=window(sig.theta_error,t0,t1,method(cfg,'theta_error'));
        r.metrics.angle_error_peak=max(abs(atan2(sin(te),cos(te))));
    end
    fields=fieldnames(r.components); J=0;
    for n=1:numel(fields), J=J+w.(fields{n})*r.components.(fields{n}); end
    if ~isfinite(J), error('br:cost','El coste no es finito.'); end
    r.cost=J; r.valid=true;
    safety=[r.violations.current_peak r.violations.current_rms r.violations.current_i2t ...
        r.violations.voltage r.violations.overspeed r.violations.acceleration];
    r.metrics.safety_ok=~any(safety>0); % Seguridad observada en la ventana disponible
    r.metrics.performance_ok=complete && ~any([r.violations.speed_deadline r.violations.speed_hold r.violations.time]>0);
    vf=fieldnames(r.violations); vv=[];
    for n=1:numel(vf), vv=[vv reshape(r.violations.(vf{n}),1,[])]; end %#ok<AGROW>
    r.violation_score=sum(vv);
    r.feasible=~any(vv>0);
    if ~complete
        r.valid=false; r.feasible=false; r.cost=Inf; r.status='recorrido_incompleto';
        r.metrics.performance_ok=false;
    elseif r.feasible
        r.status='apto'; r.reasons={'Cumple los criterios configurados en esta traza.'};
    else
        r.status='no_apto';
    end
catch ME
    r.valid=false; r.feasible=false; r.cost=Inf; r.violation_score=Inf;
    r.status='datos_invalidos'; r.reasons={ME.message};
end
end

function r=blankResult()
v=struct('incomplete',0,'speed_deadline',0,'speed_hold',0,'time',0,...
    'current_peak',zeros(1,3),'current_rms',zeros(1,3),'current_i2t',zeros(1,3),...
    'voltage',0,'overspeed',0,'acceleration',0,'gains',zeros(1,6));
c=struct('speed',0,'terminal',0,'id',0,'iq',0,'effort',0,'slew',0,'gains',0);
m=struct('t_start',NaN,'t_end',NaN,'duration',NaN,'x_start',NaN,'x_end',NaN,...
    'complete',false,'safety_ok',NaN,'performance_ok',false,'deadline_t',NaN,'deadline_x',NaN,'speed_band',NaN,'t_acquire',Inf,...
    't_confirm',Inf,'x_acquire',NaN,'distance_fraction',Inf,'v_final',NaN,...
    'v_max',NaN,'v_min',NaN,'current_peak',nan(1,3),'current_rms',nan(1,3),...
    'current_i2t',nan(1,3),'voltage_applied_peak',NaN,'voltage_requested_peak',NaN,...
    'current_margin',NaN,'voltage_margin',NaN,'acceleration_peak',NaN,...
    'gain_factors',nan(1,6),'gain_distance',NaN,'speed_rmse',NaN,...
    'terminal_error',NaN,'requested_overlimit_fraction',NaN,...
    'speed_sensor_rmse',NaN,'angle_error_peak',NaN);
r=struct('valid',false,'feasible',false,'status','no_evaluado','reasons',{{}},...
    'violations',v,'violation_score',Inf,'cost',Inf,'metrics',m,'components',c);
end

function [c,w,K,K0,lo,hi]=checkConfig(cfg,K)
c=cfg.eval;
for f={'x_start','length','v_target','speed_band_abs','speed_band_rel','settle_hold','deadline_fraction'}
    a=c.(f{1});
    if ~isnumeric(a)||~isscalar(a)||~isfinite(a), error('br:cfg','cfg.eval.%s debe ser escalar finito.',f{1}); end
end
if c.length<=0 || c.speed_band_abs<0 || c.speed_band_rel<0 || c.settle_hold<0 || c.deadline_fraction<=0 || c.deadline_fraction>1
    error('br:cfg','Longitud, banda, dwell o fraccion del recorrido no validos.');
end
if ~isscalar(c.hold_to_end), error('br:cfg','hold_to_end debe ser escalar.'); end
c.hold_to_end=logical(c.hold_to_end);
c.band=max(c.speed_band_abs,c.speed_band_rel*abs(c.v_target));
if ~isfield(c,'time_limit'), c.time_limit=NaN; end
positiveOptional(c.time_limit,'time_limit');
L=cfg.limits;
c.current_peak=vector3(L.current_peak,'current_peak',false);
c.current_rms=optionalVector3(L,'current_rms');
c.current_i2t=optionalVector3(L,'current_i2t');
c.voltage_dq=L.voltage_dq;
if ~isscalar(c.voltage_dq)||~isfinite(c.voltage_dq)||c.voltage_dq<=0, error('br:cfg','Limite voltage_dq invalido.'); end
c.overspeed=optionalScalar(L,'overspeed'); c.acceleration=optionalScalar(L,'acceleration');
positiveOptional(c.overspeed,'overspeed'); positiveOptional(c.acceleration,'acceleration');
c.itol=optionalScalar(L,'current_abs_tolerance',0); c.utol=optionalScalar(L,'voltage_abs_tolerance',0);
if ~isfinite(c.itol)||c.itol<0||~isfinite(c.utol)||c.utol<0, error('br:cfg','Tolerancias absolutas invalidas.'); end
for f={'v','i','u'}
    a=cfg.cost.scales.(f{1});
    if ~isscalar(a)||~isfinite(a)||a<=0, error('br:cfg','Escala %s debe ser positiva y finita.',f{1}); end
end
w=struct('speed',0,'terminal',0,'id',0,'iq',0,'effort',0,'slew',0,'gains',0);
fn=fieldnames(w);
for n=1:numel(fn)
    if isfield(cfg.cost.weights,fn{n}), w.(fn{n})=cfg.cost.weights.(fn{n}); end
    a=w.(fn{n});
    if ~isnumeric(a)||~isscalar(a)||~isfinite(a)||a<0, error('br:cfg','Peso %s invalido.',fn{n}); end
end
K=reshape(double(K),1,[]); K0=reshape(double(cfg.gains.theory),1,[]);
if numel(K)~=6||numel(K0)~=6||any(~isfinite(K)|K<0)||any(~isfinite(K0)|K0<0)
    error('br:cfg','Se requieren seis ganancias PI teoricas y candidatas no negativas y finitas.');
end
active=true(1,6);
if isfield(cfg.gains,'active'), active=logical(reshape(cfg.gains.active,1,[])); end
if numel(active)~=6||any(active & K0==0)||any(K0>0 & K==0)
    error('br:cfg','Una ganancia teorica cero solo se admite inactiva; candidatas para teoricas positivas deben ser positivas.');
end
lo=reshape(double(cfg.gains.lower_factor),1,[]); hi=reshape(double(cfg.gains.upper_factor),1,[]);
if isscalar(lo), lo=repmat(lo,1,6); end
if isscalar(hi), hi=repmat(hi,1,6); end
if numel(lo)~=6||numel(hi)~=6||any(~isfinite(lo)|lo<=0)||any(~isfinite(hi)|hi<lo)
    error('br:cfg','Factores de limites de ganancias invalidos.');
end
end

function requireField(s,f)
if ~isfield(s,f)||isempty(s.(f)), error('br:missingSignal','Falta la senal %s.',f); end
end

function s=checkSignal(s,name,nc)
if ~isstruct(s)||~isfield(s,'t')||~isfield(s,'y'), error('br:signal','Senal %s sin t/y.',name); end
s.t=double(s.t(:)); s.y=double(s.y);
if nc==1 && isvector(s.y), s.y=s.y(:); end
if numel(unique(s.t))<2 || size(s.y,1)~=numel(s.t)||size(s.y,2)~=nc||ndims(s.y)>2
    error('br:signal','Dimensiones invalidas en %s: se esperan Nx%d y N>=2.',name,nc);
end
if ~isreal(s.t)||~isreal(s.y)||any(~isfinite(s.t))||any(~isfinite(s.y(:)))||any(diff(s.t)<0)
    error('br:signal','%s contiene datos no finitos/complejos o tiempo decreciente.',name);
end
end

function cover(s,a,b,name)
if s.t(1)>a+timeTol(a)||s.t(end)<b-timeTol(b)
    error('br:coverage','La senal %s no cubre todo el intervalo; no se permite extrapolacion.',name);
end
end

function t=forwardCrossing(s,x,tol,tmin)
if nargin<4, tmin=s.t(1); end
t=NaN;
if abs(valueAt(s,tmin,'linear')-x)<=tol, t=tmin; return; end
for n=1:numel(s.t)-1
    if s.t(n+1)<tmin, continue; end
    if s.y(n)<x && s.y(n+1)>=x && s.y(n+1)>s.y(n)
        z=s.t(n)+(x-s.y(n))*(s.t(n+1)-s.t(n))/(s.y(n+1)-s.y(n));
        if z>=tmin-timeTol(tmin), t=max(z,tmin); return; end
    end
end
end

function m=method(cfg,name)
m='linear';
if any(strcmp(name,{'vref','idref','iqref'})), m='previous'; end
if isfield(cfg,'logging')&&isfield(cfg.logging,'interpolation')&&isfield(cfg.logging.interpolation,name)
    m=char(cfg.logging.interpolation.(name));
end
if ~any(strcmp(m,{'linear','previous'})), error('br:interp','Interpolacion no admitida para %s: %s.',name,m); end
end

function y=valueAt(s,t,m)
% Permite muestras repetidas en discontinuidades. En cada nodo se toma
% el ultimo valor (convencion por la derecha). Entre nodos, linear usa
% el ultimo valor del nodo izquierdo y el primero del derecho.
[tu,first]=unique(s.t,'first'); [~,last]=unique(s.t,'last');
t=max(tu(1),min(tu(end),t(:))); % redondeo fronteras, nunca sustituye cover
idx=interp1(tu,(1:numel(tu))',t,'previous');
y=s.y(last(idx),:);
if strcmp(m,'linear')
    next=min(idx+1,numel(tu));
    use=idx<numel(tu) & t>tu(idx);
    if any(use)
        fraction=(t(use)-tu(idx(use)))./(tu(next(use))-tu(idx(use)));
        y(use,:)=y(use,:)+bsxfun(@times,s.y(first(next(use)),:)-y(use,:),fraction);
    end
end
end

function y=leftAt(s,t,m)
[tu,first]=unique(s.t,'first'); [~,last]=unique(s.t,'last');
t=t(:); y=valueAt(s,t,m);
[exact,loc]=ismember(t,tu);
if strcmp(m,'linear')
    y(exact,:)=s.y(first(loc(exact)),:);
else
    use=exact & loc>1;
    y(use,:)=s.y(last(loc(use)-1),:);
end
end

function [t,y]=window(s,a,b,m)
inside=s.t>=a & s.t<=b;
t=[a;s.t(inside);b];
y=[valueAt(s,a,m);s.y(inside,:);valueAt(s,b,m)];
end

function z=nodes(a,b,varargin)
z=[a;b];
for n=1:numel(varargin)
    s=varargin{n}; z=[z;s.t(s.t>a&s.t<b)]; %#ok<AGROW>
end
z=unique(z);
end

function [q,weights]=gaussNodes(z)
h=diff(z); mid=(z(1:end-1)+z(2:end))/2;
q=[mid-h/(2*sqrt(3)); mid+h/(2*sqrt(3))];
weights=[h/2;h/2];
end

function v=integralSquare(s,a,b,m)
z=nodes(a,b,s); [q,h]=gaussNodes(z); y=valueAt(s,q,m);
v=sum(bsxfun(@times,y.^2,h),1);
end

function v=integralError(s,r,a,b,ms,mr)
z=nodes(a,b,s,r); [q,h]=gaussNodes(z);
d=valueAt(s,q,ms)-valueAt(r,q,mr); v=sum(h.*d.^2);
end

function out=bandIntervals(s,a,b,low,high,m)
t=nodes(a,b,s);
if strcmp(m,'linear')
    yl=valueAt(s,t(1:end-1),m); yr=leftAt(s,t(2:end),m);
    extra=[];
    for n=1:numel(t)-1
        if yr(n)==yl(n), continue; end
        for limit=[low high]
            f=(limit-yl(n))/(yr(n)-yl(n));
            if f>0 && f<1, extra(end+1,1)=t(n)+f*(t(n+1)-t(n)); end %#ok<AGROW>
        end
    end
    t=unique([t;extra]);
end
mid=(t(1:end-1)+t(2:end))/2;
z=valueAt(s,mid,m);
tol=64*eps(max([1 abs(low) abs(high)]));
good=z>=low-tol & z<=high+tol;
badTimes=s.t(s.y<low-tol | s.y>high+tol);
boundarygood=~ismember(t,badTimes);
starts=find(good & [true;~good(1:end-1)|~boundarygood(2:end-1)]);
ends=find(good & [~good(2:end)|~boundarygood(2:end-1);true]);
out=[t(starts) t(ends+1)];
last=valueAt(s,b,m);
if last<low-tol || last>high+tol || ~boundarygood(end)
    if ~isempty(out)&&abs(out(end,2)-b)<=timeTol(b)
        out(end,2)=b-2*timeTol(b);
    end
end
end

function d=durationOverNorm(s,a,b,limit,m)
t=nodes(a,b,s); yl=valueAt(s,t(1:end-1),m); yr=leftAt(s,t(2:end),m); d=0;
for n=1:numel(t)-1
    h=t(n+1)-t(n);
    if strcmp(m,'previous')
        d=d+h*(norm(yl(n,:))>limit);
    else
        y0=yl(n,:); dy=yr(n,:)-y0;
        A=sum(dy.^2); B=2*sum(y0.*dy); C=sum(y0.^2)-limit^2;
        cuts=[0 1];
        if A>0
            disc=B^2-4*A*C;
            if disc>=0
                roots2=[(-B-sqrt(disc))/(2*A),(-B+sqrt(disc))/(2*A)];
                cuts=sort([cuts roots2(roots2>0&roots2<1)]);
            end
        end
        for j=1:numel(cuts)-1
            mid=(cuts(j)+cuts(j+1))/2;
            if norm(y0+mid*dy)>limit, d=d+h*(cuts(j+1)-cuts(j)); end
        end
    end
end
end

function x=optionalScalar(s,f,default)
if nargin<3, default=NaN; end
if isfield(s,f), x=s.(f); else, x=default; end
if ~isnumeric(x)||~isscalar(x), error('br:cfg','%s debe ser escalar.',f); end
end

function positiveOptional(x,name)
if ~isnumeric(x)||~isscalar(x)||isinf(x)||(~isnan(x)&&x<=0), error('br:cfg','%s debe ser positivo o NaN (desactivado).',name); end
end

function x=vector3(x,name,optional)
x=reshape(double(x),1,[]);
if isscalar(x), x=repmat(x,1,3); end
if numel(x)~=3||any(isinf(x))||any(x<=0)||(~optional&&any(isnan(x)))
    error('br:cfg','%s debe tener tres limites positivos%s.',name,optionalSuffix(optional));
end
end

function x=optionalVector3(s,f)
if isfield(s,f), x=vector3(s.(f),f,true); else, x=nan(1,3); end
end

function s=optionalSuffix(optional)
if optional, s=' o NaN para desactivar'; else, s=' finitos'; end
end

function t=timeTol(x)
t=128*eps(max(1,abs(x)));
end
