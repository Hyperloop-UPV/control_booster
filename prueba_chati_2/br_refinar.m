function C=br_refinar(parents,cfg,n,seed)
%BR_REFINAR Busqueda local acotada alrededor de la lista corta.
% Heuristica economica; no garantiza optimo global ni robustez formal.
if n==0,C=parents([]);return,end
U=2*br_muestrear(n,6,'lhs',seed)-1;
lo=reshape(cfg.gains.lower_factor,1,[])+zeros(1,6);
hi=reshape(cfg.gains.upper_factor,1,[])+zeros(1,6);
C=repmat(parents(1),n,1); active=reshape(logical(cfg.gains.active),1,[]);
for j=1:n
    p=parents(1+mod(j-1,numel(parents))); factors=p.factors;
    factors(active)=factors(active).*exp(cfg.search.refine_radius*U(j,active));
    factors=max(lo,min(hi,factors));factors(~active)=1;
    C(j)=p; C(j).id=sprintf('refinado_%04d',j);
    C(j).factors=factors;C(j).K=reshape(cfg.gains.theory,1,[]).*factors;
    C(j).origin='refinamiento_local';
end
end
