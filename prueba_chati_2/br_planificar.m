function plan=br_planificar(cfg)
%BR_PLANIFICAR Cuenta llamadas maximas ANTES de disponer de la planta.
d=sum([cfg.uncertainty.enabled]); ds=sum([cfg.stress.ranges.enabled]);
nf=sum([cfg.stress.faults.enabled]);
plan.nominal=cfg.search.candidates;
plan.n_training=max(cfg.search.training,2*d+3);
plan.training=cfg.search.keep_nominal*plan.n_training;
plan.refinement=cfg.search.local_refine*plan.n_training;
plan.validation=cfg.search.finalists*cfg.search.validation;
plan.montecarlo=cfg.mc.n;
plan.n_stress=max(cfg.stress.n,2*ds+4+nf);
plan.stress=double(cfg.stress.enabled)*min(cfg.search.finalists,cfg.stress.on_finalists)*plan.n_stress;
plan.adversarial=double(cfg.stress.enabled)*min(cfg.search.finalists,cfg.stress.on_finalists)*cfg.stress.adversarial_budget;
plan.total=plan.nominal+plan.training+plan.refinement+plan.validation+plan.montecarlo+plan.stress+plan.adversarial;
plan.hard_cap=cfg.execution.max_simulations;
plan.hours=plan.total*cfg.execution.seconds_per_run/3600;
fprintf('\nPLAN (maximo aproximado, antes de reutilizar ensayos):\n');
fprintf('Nominal %d; robustez inicial %d; refinamiento %d; validacion %d\n',...
    plan.nominal,plan.training,plan.refinement,plan.validation);
fprintf('IID final %d; fallos acumulados %d; adversario %d; TOTAL %d\n',...
    plan.montecarlo,plan.stress,plan.adversarial,plan.total);
fprintf('Limite duro %d corridas; el presupuesto temporal se comprueba entre corridas.\n',plan.hard_cap);
if isfinite(plan.hours),fprintf('Estimacion temporal: %.2f horas.\n',plan.hours);end
if plan.total>plan.hard_cap
    warning('br:budget','El plan excede el limite de corridas. Ajustar antes de ejecutar.');
end
if d==0,fprintf('ATENCION: no hay incertidumbres operativas habilitadas.\n');end
if ds==0&&nf==0,fprintf('ATENCION: faltan rangos severos/fallos; stress todavia seria nominal.\n');end
n0=ceil(log(1-cfg.mc.confidence)/log(1-cfg.mc.failure_target));
fprintf('Con cero fallos IID hacen falta %d ensayos para cota %.3g a confianza %.1f%%.\n',...
    n0,cfg.mc.failure_target,100*cfg.mc.confidence);
end
