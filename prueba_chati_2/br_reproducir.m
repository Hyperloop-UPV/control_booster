function [r,s,meta]=br_reproducir(file,cfg)
%BR_REPRODUCIR Repetir exactamente candidato/escenario/semilla guardados.
% No reasigna ganancias al modelo original ni al hardware.
q=load(file,'record');record=q.record;
if nargin<2
    q=load(fullfile(fileparts(file),'resumen.mat'),'out');cfg=q.out.config;
end
br_validar_config(cfg,true);
[s,meta]=cfg.execution.runner(cfg,record.candidate,record.scenario);
r=br_evaluar(s,cfg,record.candidate.K);
end
