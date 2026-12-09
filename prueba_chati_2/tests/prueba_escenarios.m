function report = prueba_escenarios()
%PRUEBA_ESCENARIOS Pruebas sinteticas, sin Simulink ni parametros del motor.
% Ejecutar con carpeta raiz y tests en path. No valida la planta ni los PI.

nChecks = 0;
rng(243,'twister'); before = rng;
U = br_muestrear(31,4,'lhs',73);
after = rng;
assert(isequal(before,after)); nChecks=nChecks+1;
assert(isequal(U,br_muestrear(31,4,'lhs',73))); nChecks=nChecks+1;
for j = 1:4
    assert(isequal(sort(floor(31*U(:,j))), (0:30).'));
end
nChecks=nChecks+1;
assert(all(U(:)>=0 & U(:)<1)); nChecks=nChecks+1;
assert(isequal(size(br_muestrear(8,0,'lhs',1)),[8 0])); nChecks=nChecks+1;
mustFail(@() br_muestrear(2,2,'sobol',1),'BR:Sampling:Method'); nChecks=nChecks+1;

cfg = localConfig();
C = br_candidatos(cfg,24,17);
assert(numel(C)==24 && isequal(C(1).K,cfg.gains.theory)); nChecks=nChecks+1;
for k = 1:4
    assert(isequal(C(k).K,cfg.gains.theory) && C(k).filter_id==cfg.filters.modes(k));
end
nChecks=nChecks+1;
for k = 1:numel(C)
    assert(all(C(k).factors>=0.8) && all(C(k).factors<=1.2));
end
nChecks=nChecks+1;
assert(isequal(C,br_candidatos(cfg,24,17))); nChecks=nChecks+1;
mustFail(@() br_candidatos(cfg,2,17),'BR:Candidates:Budget'); nChecks=nChecks+1;
cfgZero = cfg; cfgZero.gains.theory(2)=0; cfgZero.gains.active(2)=false;
CZ = br_candidatos(cfgZero,12,4);
assert(all(arrayfun(@(c)c.K(2)==0,CZ))); nChecks=nChecks+1;

S = br_escenarios(cfg,'nominal',1,19);
assert(numel(S)==1 && S.values.Resistencia==1 && S.values.m==10 && isempty(S.fault)); nChecks=nChecks+1;
S = br_escenarios(cfg,'screening',8,19);
assert(numel(S)==8 && any(arrayfun(@(s)s.values.Resistencia==0.9,S)) && ...
    any(arrayfun(@(s)s.values.m==11,S))); nChecks=nChecks+1;
mustFail(@() br_escenarios(cfg,'screening',2,19),'BR:Scenario:Budget'); nChecks=nChecks+1;
SL = br_escenarios(cfg,'lhs',50,21);
assert(isequal(SL,br_escenarios(cfg,'lhs',50,21))); nChecks=nChecks+1;
assert(numel(unique([SL.seed]))==50); nChecks=nChecks+1;
for k = 1:numel(SL)
    assert(SL(k).values.Resistencia>=0.9 && SL(k).values.Resistencia<=1.1);
    assert(SL(k).values.m>=9 && SL(k).values.m<=11);
end
nChecks=nChecks+1;

cfgCor=cfg; cfgCor.sampling.correlation=[1 .8;.8 1];
mustFail(@() br_escenarios(cfgCor,'lhs',10,1),'BR:Scenario:CorrelatedLHS'); nChecks=nChecks+1;
SI = br_escenarios(cfgCor,'iid',1000,21);
M = vertcat(SI.latent); R = corrcoef(M);
assert(R(1,2)>.6); nChecks=nChecks+1;
assert(isequal(SI,br_escenarios(cfgCor,'iid',1000,21))); nChecks=nChecks+1;
cfgBadCor=cfg; cfgBadCor.sampling.correlation=[1 2;2 1];
mustFail(@() br_escenarios(cfgBadCor,'iid',10,1),'BR:Scenario:Correlation'); nChecks=nChecks+1;

cfgA=cfg; cfgA.sampling.accept=@(v) v.Resistencia>=1;
SA = br_escenarios(cfgA,'iid',60,7);
assert(all(arrayfun(@(s)s.values.Resistencia>=1,SA))); nChecks=nChecks+1;
mustFail(@() br_escenarios(cfgA,'screening',8,7),'BR:Scenario:Inadmissible'); nChecks=nChecks+1;
cfgA.sampling.accept=@(~) false; cfgA.sampling.max_attempts=10;
mustFail(@() br_escenarios(cfgA,'iid',10,7),'BR:Scenario:RejectionBudget'); nChecks=nChecks+1;

cfgDist=cfg;
cfgDist.uncertainty(1).distribution='truncnormal'; cfgDist.uncertainty(1).sigma=.03;
cfgDist.uncertainty(2).distribution='triangular'; cfgDist.uncertainty(2).integer=true;
SD = br_escenarios(cfgDist,'iid',200,43);
assert(all(arrayfun(@(s)s.values.m==round(s.values.m),SD))); nChecks=nChecks+1;
assert(all(arrayfun(@(s)s.values.Resistencia>=.9 && s.values.Resistencia<=1.1,SD))); nChecks=nChecks+1;
SD0=br_escenarios(cfgDist,'nominal',1,43);
assert(SD0.values.Resistencia==1 && SD0.values.m==10); nChecks=nChecks+1;

fault1=struct('name','corriente_desplazada','enabled',true,'channel','current', ...
    'type','bias','start',.02,'duration',.01,'magnitude',[1 2 3],'factor',1);
fault2=struct('name','velocidad_ausente','enabled',true,'channel','speed', ...
    'type','dropout','start',.02,'duration',.01,'magnitude',0,'factor',1);
cfg.stress.ranges=cfg.uncertainty; cfg.stress.faults=[fault1 fault2];
SS=br_escenarios(cfg,'stress',12,19);
assert(numel(SS)==12 && isempty(SS(1).fault) && numel(SS(2).fault)==2); nChecks=nChecks+1;
assert(any(arrayfun(@(s)numel(s.fault)==1,SS))); nChecks=nChecks+1;
cfg.stress.ranges=struct([]);
SS0=br_escenarios(cfg,'stress',4,19);
assert(numel(SS0)==4 && isempty(SS0(1).latent) && numel(SS0(2).fault)==2); nChecks=nChecks+1;
cfg.stress.faults=[fault1 fault1];
mustFail(@() br_escenarios(cfg,'stress',10,19),'BR:Scenario:FaultOverlap'); nChecks=nChecks+1;

report=struct('passed',true,'checks',nChecks,'scope','solo logica de generacion; no planta');
fprintf('prueba_escenarios: %d comprobaciones correctas.\n',nChecks);
end

function cfg = localConfig()
cfg.gains.theory=[1 2 3 4 5 6];
cfg.gains.lower_factor=.8; cfg.gains.upper_factor=1.2;
cfg.gains.active=true(1,6); cfg.filters.modes=0:3;
p=struct('name','R','binding','Resistencia','nominal',1,'lower',.9,'upper',1.1, ...
    'distribution','uniform','sigma',NaN,'enabled',true,'integer',false);
q=p; q.name='masa'; q.binding='m'; q.nominal=10; q.lower=9; q.upper=11;
cfg.uncertainty=[p q];
cfg.sampling.correlation=[]; cfg.sampling.accept=[];
end

function mustFail(fun,id)
failed=false;
try
    fun();
catch err
    failed=strncmp(err.identifier,id,numel(id));
    if ~failed, rethrow(err); end
end
assert(failed,'No se produjo el error esperado %s.',id);
end
