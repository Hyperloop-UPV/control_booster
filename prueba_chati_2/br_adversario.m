function a=br_adversario(cfg,C,S0,r0,runOne)
%BR_ADVERSARIO Busca combinaciones peores dentro de rangos severos.
% Busqueda por coordenadas con reinicios aleatorios; presupuesto estricto.
% Complemento de casos dirigidos/Monte Carlo, NO maximo global demostrado.
% Semilla de ruido fija al mover parametros para no perseguir ruido distinto.
P=cfg.stress.ranges;P=P([P.enabled]);
budget=cfg.stress.adversarial_budget;
a=struct('status','sin_parametros_activos','calls',0,'worst_scenario',S0,...
    'worst_result',r0,'history',{{}},'scope','peor caso ENCONTRADO; sin garantia global');
if isempty(P)||budget<=0,return,end
U=br_muestrear(budget,numel(P),'iid',cfg.seed+700);
best=S0;br=r0;
for k=1:budget
    s=best;s.id=sprintf('adversario_%04d',k);s.kind='adversarial';
    s.latent=[]; % coordenadas fisicas: no son muestras de una probabilidad
    % 3/4 ensayos exploran bordes/vecindad; 1/4 reinicia todos los parametros.
    if mod(k,4)==0
        dims=1:numel(P);
    else
        dims=1+mod(floor((k-1)/3),numel(P));
    end
    for j=dims
        p=P(j);
        if mod(k,4)==0,x=p.lower+(p.upper-p.lower)*U(k,j);
        elseif mod(k,3)==1,x=p.lower;
        elseif mod(k,3)==2,x=p.upper;
        else
            cur=p.nominal;if isfield(s.values,p.binding),cur=s.values.(p.binding);end
            x=cur+0.25*(p.upper-p.lower)*(2*U(k,j)-1);
            x=min(p.upper,max(p.lower,x));
        end
        if p.integer,x=round(x);end
        s.values.(p.binding)=x;
    end
    if ~isempty(cfg.sampling.accept)&&~cfg.sampling.accept(s.values),continue,end
    r=runOne(C,s,sprintf('%04d',k));a.calls=a.calls+1;
    a.history{end+1}=struct('scenario',s,'result',r); %#ok<AGROW>
    if worse(r,br),best=s;br=r;end
end
a.worst_scenario=best;a.worst_result=br;a.status='completo';
end
function w=worse(a,b)
% Violaciones fisicas demostradas primero; luego infeasibilidad y exceso.
ka=key(a);kb=key(b);j=find(ka~=kb,1);w=~isempty(j)&&ka(j)>kb(j);
end
function k=key(r)
unsafe=isfinite(r.metrics.safety_ok)&&~r.metrics.safety_ok;
k=[unsafe,~r.feasible,r.violation_score,r.cost];k(isnan(k))=Inf;
end
