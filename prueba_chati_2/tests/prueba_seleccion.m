function prueba_seleccion()
%PRUEBA_SELECCION Cotas binomiales y ranking separados de Simulink.
b=br_binomial(0,300,.95);
assert(abs(b.upper-(1-.05^(1/300)))<1e-13&&b.upper<.01);
bb=br_binomial(10,10,.95);assert(bb.upper==1);
bb=br_binomial(0,0,.95);assert(isnan(bb.upper));
cfg=br_configurar();cfg.gains.theory=ones(1,6);
cfg.filters.modes=0;C=br_candidatos(cfg,2,5);
base=br_evaluar(struct(),cfg,ones(1,6));
base.valid=true;base.feasible=true;base.cost=5;base.violation_score=0;
base.metrics.distance_fraction=.4;base.metrics.current_margin=.2;base.metrics.voltage_margin=.1;
R=repmat({base},2,10);
for k=1:10,R{2,k}.cost=1;end
R{2,1}.feasible=false;R{2,1}.violation_score=.01;
A=br_resumir(C,R,cfg);assert(A(1).index==1&&A(1).feasible);
rec=br_recomendar(A);assert(strcmp(rec.robusta.id,C(1).id));
for k=1:2,R{k,1}.feasible=false;end
A=br_resumir(C,R,cfg);rr=br_recomendar(A);assert(isempty(rr.robusta));
% Columnas admitidas sin expansion implicita 6x6.
cfg.gains.theory=ones(6,1);cfg.gains.active=true(6,1);
cfg.gains.lower_factor=.8*ones(6,1);cfg.gains.upper_factor=1.2*ones(6,1);
CC=br_refinar(C,cfg,4,6);assert(all(arrayfun(@(c)isequal(size(c.K),[1 6]),CC)));
br_resumir(C,R,cfg);
fprintf('prueba_seleccion: OK\n');
end
