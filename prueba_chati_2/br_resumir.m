function A=br_resumir(C,R,cfg)
%BR_RESUMIR Restricciones primero; despues media/CVaR/peor caso observado.
% R es cell [numel(C), numero escenarios] de resultados br_evaluar.
% No se descartan casos fallidos al promediar. CVaR empirico pondera la
% fraccion de cola exacta (incluye peso parcial de la muestra frontera).
assert(size(R,1)==numel(C)&&size(R,2)>0,'Dimensiones de resultados invalidas.');
w=cfg.robust.weights(:).';
assert(numel(w)==3&&all(isfinite(w))&&all(w>=0)&&sum(w)>0,'Pesos robustos invalidos');
w=w/sum(w); tail=cfg.robust.tail_fraction;
assert(tail>0&&tail<=1,'tail_fraction debe estar en (0,1]');
proto=struct('index',0,'id','','K',[],'filter_id',0,'n',0,'feasible',false,...
    'invalid_count',0,'failure_count',0,'violation_max',Inf,'mean_cost',Inf,...
    'cvar_cost',Inf,'worst_cost',Inf,'score',Inf,'gain_distance',NaN,...
    'worst_arrival_fraction',Inf,'current_margin',NaN,'voltage_margin',NaN,...
    'mean_effort',Inf,'mean_slew',Inf,'pareto',false);
A=repmat(proto,numel(C),1);
for i=1:numel(C)
    a=proto; a.index=i; a.id=C(i).id; a.K=C(i).K; a.filter_id=C(i).filter_id;
    a.n=size(R,2); cost=Inf(1,a.n); bad=false(1,a.n); inv=bad;
    viol=Inf(1,a.n); arrival=viol; im=nan(1,a.n); um=im; effort=viol; slew=viol;
    for j=1:a.n
        r=R{i,j}; cost(j)=r.cost; bad(j)=~r.feasible; inv(j)=~r.valid;
        viol(j)=r.violation_score;
        arrival(j)=r.metrics.distance_fraction;
        im(j)=r.metrics.current_margin; um(j)=r.metrics.voltage_margin;
        effort(j)=r.components.effort; slew(j)=r.components.slew;
    end
    a.invalid_count=sum(inv); a.failure_count=sum(bad); a.feasible=~any(bad);
    a.violation_max=max(viol);
    a.mean_cost=mean(cost); a.worst_cost=max(cost);
    cs=sort(cost,'descend'); mass=tail*a.n; full=floor(mass); part=mass-full;
    if any(~isfinite(cost))
        a.cvar_cost=Inf;
    else
        a.cvar_cost=sum(cs(1:full));
        if part>0,a.cvar_cost=a.cvar_cost+part*cs(full+1);end
        a.cvar_cost=a.cvar_cost/mass;
    end
    vals=[a.mean_cost a.cvar_cost a.worst_cost];
    a.score=sum(w(w>0).*vals(w>0)); % no 0*Inf
    k0=reshape(cfg.gains.theory,1,[]); q=ones(size(k0)); nz=k0>0; q(nz)=a.K(nz)./k0(nz);
    a.gain_distance=sqrt(mean(log(q).^2));
    a.worst_arrival_fraction=max(arrival);
    a.current_margin=minOrUnknown(im); a.voltage_margin=minOrUnknown(um);
    a.mean_effort=mean(effort); a.mean_slew=mean(slew);
    A(i)=a;
end
key=[[A.feasible].'==0,[A.invalid_count].',[A.failure_count].',...
    [A.violation_max].',[A.score].',[A.gain_distance].'];
key(isnan(key))=Inf; [~,ord]=sortrows(key,1:size(key,2)); A=A(ord);
ix=find([A.feasible]);
obj=[[A(ix).cvar_cost].',[A(ix).gain_distance].',...
    -[A(ix).current_margin].',[A(ix).worst_arrival_fraction].'];
for j=1:numel(ix)
    dominated=any(all(bsxfun(@le,obj,obj(j,:)),2)&any(bsxfun(@lt,obj,obj(j,:)),2));
    A(ix(j)).pareto=~dominated;
end
end
function x=minOrUnknown(v)
if any(~isfinite(v)),x=NaN;else,x=min(v);end
end
