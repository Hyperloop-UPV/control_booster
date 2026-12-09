function out=br_demo()
%BR_DEMO Ejemplo INFORMATICO sin Simulink y sin las LUT del motor.
% Utiliza trazas sinteticas definidas en br_demo_runner; NINGUNA ganancia
% ni respuesta obtenida aqui es un resultado del booster ni una prediccion.
cfg=br_configurar();
cfg.execution.mode='demo';cfg.execution.runner=@br_demo_runner;
cfg.execution.output_dir=fullfile(fileparts(mfilename('fullpath')),'resultados_DEMO');
cfg.execution.max_simulations=400;cfg.execution.max_wall_seconds=600;
cfg.execution.resume=false;
cfg.gains.theory=ones(1,6);
cfg.eval.length=10;cfg.eval.v_target=5;cfg.eval.speed_band_abs=.1;cfg.eval.settle_hold=.04;
cfg.limits.current_peak=[40 40 40];cfg.limits.voltage_dq=110;cfg.limits.overspeed=6;
cfg.cost.scales=struct('v',5,'i',40,'u',110);
cfg.uncertainty=cfg.uncertainty([1 3]);
for j=1:2
    cfg.uncertainty(j).enabled=true;cfg.uncertainty(j).nominal=1;
    cfg.uncertainty(j).lower=.9;cfg.uncertainty(j).upper=1.1;
end
cfg.sampling.distribution_confirmed=true;
cfg.stress.ranges=cfg.uncertainty;
for j=1:2,cfg.stress.ranges(j).lower=.5;cfg.stress.ranges(j).upper=1.8;end
cfg.stress.faults=cfg.stress.faults(1:2);
for j=1:2
    cfg.stress.faults(j).enabled=true;cfg.stress.faults(j).start=.5;
    cfg.stress.faults(j).duration=.7;cfg.stress.faults(j).magnitude=0;
end
cfg.stress.faults(1).magnitude=35;
cfg.search.candidates=16;cfg.search.keep_nominal=4;cfg.search.training=7;
cfg.search.local_refine=4;cfg.search.finalists=2;cfg.search.validation=8;
cfg.mc.n=30;cfg.stress.n=12;cfg.stress.on_finalists=2;cfg.stress.adversarial_budget=6;
fprintf('\nDEMO SINTETICA: no ejecuta ni valida el modelo Hyperloop.\n');
out=br_ejecutar(cfg,'buscar');
end
