function prueba_metricas()
%PRUEBA_METRICAS Pruebas sinteticas del evaluador, sin Simulink ni LUT.
% Los canales se construyen para aislar cada criterio; no son una planta
% fisica del booster ni constituyen validacion de control/ganancias.
% Ejecutar desde carpeta del paquete: addpath('tests'); prueba_metricas
[c,s,K]=fixture();
r=br_evaluar(s,c,K);
assert(r.valid&&r.feasible&&r.metrics.safety_ok,'Referencia sintetica debe cumplir.');
fields=fieldnames(r); mfields=fieldnames(r.metrics); vfields=fieldnames(r.violations);

% Picos en la malla de corriente, invisible en malla de velocidad.
a=s; a.iabc=ss([0;.123;.124;.125;1],[1 0 0;1 0 0;11 0 0;1 0 0;1 0 0]);
r=br_evaluar(a,c,K);
assert(r.valid&&~r.feasible&&r.metrics.current_peak(1)==11&&~r.metrics.safety_ok);

% Limite de modulo dq: dos componentes menores al limite no bastan.
a=s; a.vdq_apl=ss([0;1],[8 8;8 8]);
r=br_evaluar(a,c,K);
assert(r.valid&&~r.feasible&&r.violations.voltage>0);

% Peticion prelimitador alta no es una violacion de tension aplicada.
a=s; a.vdq_pre=ss([0;1],[100 0;100 0]);
r=br_evaluar(a,c,K);
assert(r.feasible&&abs(r.metrics.requested_overlimit_fraction-1)<1e-12);

% Alcanzar antes del 50% y mantener: exito. Llegada entre muestras exacta.
a=s; a.v=ss([0;.2;1],[0;10;10]);
r=br_evaluar(a,c,K);
assert(r.feasible&&abs(r.metrics.t_acquire-.196)<1e-12);
assert(r.metrics.distance_fraction<.5);

% Alcanzar en 60%: rechazo aunque la velocidad final sea correcta.
a=s; a.v=ss([0;.6;1],[0;10;10]);
r=br_evaluar(a,c,K);
assert(r.valid&&~r.feasible&&r.violations.speed_deadline>0);

% Cruce temprano fugaz y establecimiento tardio: rechazo.
a=s; a.v=ss([0;.2;.3;.6;1],[0;10;5;10;10]);
r=br_evaluar(a,c,K);
assert(~r.feasible&&r.metrics.t_acquire>.5);

% Mantenerse hasta el fin exige no perder velocidad tras alcanzarla.
a=s; a.v=ss([0;.2;.7;1],[0;10;10;9]);
r=br_evaluar(a,c,K);
assert(r.valid&&~r.feasible&&r.violations.speed_hold>0);
cc=c; cc.eval.hold_to_end=false;
r=br_evaluar(a,cc,K); assert(r.feasible);

% Dwell confirma la llegada, puede terminar despues de cruzar 50%.
a=s; a.v=ss([0;.49;1],[0;10;10]); cc=c; cc.eval.settle_hold=.3;
r=br_evaluar(a,cc,K);
assert(r.feasible&&r.metrics.t_acquire<.5&&r.metrics.t_confirm>.5);

% Tramo empieza en x_start, que no tiene por que ser x(0).
a=s; a.x=ss([0;.2;1.2],[-2;0;10]);
for f={'v','iabc','vdq_pre','vdq_apl'}
    z=a.(f{1}); z.t(end)=1.2; a.(f{1})=z;
end
r=br_evaluar(a,c,K);
assert(r.feasible&&abs(r.metrics.t_start-.2)<1e-12&&abs(r.metrics.duration-1)<1e-12);

% Final interpolado entre muestras: no usar ultima muestra fuera del tramo.
a=s; a.x=ss([0;.8;1.2],[0;8;12]);
for f={'v','iabc','vdq_pre','vdq_apl'}
    z=a.(f{1}); z.t(end)=1.2; a.(f{1})=z;
end
r=br_evaluar(a,c,K);
assert(r.feasible&&abs(r.metrics.t_end-1)<1e-12);

% Recorrido incompleto conserva seguridad observada, nunca gana por coste.
a=s; a.x.y(end)=9;
a.iabc=ss([0;.5;1],[1 0 0;15 0 0;1 0 0]);
r=br_evaluar(a,c,K);
assert(~r.valid&&~r.feasible&&isinf(r.cost)&&strcmp(r.status,'recorrido_incompleto'));
assert(r.metrics.current_peak(1)==15&&~r.metrics.safety_ok);
assert(isequal(fieldnames(r),fields)&&isequal(fieldnames(r.metrics),mfields));
assert(isequal(fieldnames(r.violations),vfields));

% Datos no finitos, falta de canal y cobertura insuficiente: no extrapolar.
a=s; a.iabc.y(1,1)=NaN; r=br_evaluar(a,c,K); assert(~r.valid&&isinf(r.cost));
a=rmfield(s,'vdq_apl'); r=br_evaluar(a,c,K); assert(~r.valid);
a=s; a.iabc.t(end)=.9; r=br_evaluar(a,c,K); assert(~r.valid);

% Limite de ganancia no se puede comprar con buen tracking.
r=br_evaluar(s,c,1.3*K); assert(r.valid&&~r.feasible&&any(r.violations.gains>0));
cc=c; cc.gains.theory(1)=0; cc.gains.active=[false true true true true true];
kk=K; kk(1)=0; r=br_evaluar(s,cc,kk); assert(r.feasible&&isfinite(r.cost));
kk(1)=1; r=br_evaluar(s,cc,kk); assert(r.valid&&~r.feasible);

% Malla variable: integral cuadratica exacta de una recta, invariante.
a=s; a.v=ss([0;.1;.8;1],[0;1;8;10]); cc=c; cc.cost.weights.speed=1;
r1=br_evaluar(a,cc,K);
a.v=ss(linspace(0,1,101)',linspace(0,10,101)'); r2=br_evaluar(a,cc,K);
assert(abs(r1.components.speed-1/3)<1e-12);
assert(abs(r1.components.speed-r2.components.speed)<1e-12);

% Referencia discreta: no interpolar una rampa artificial entre escalones.
a=s; a.v=ss([0;1],[0;0]); a.vref=ss([0;.5;1],[0;10;10]);
r=br_evaluar(a,c,K); assert(abs(r.components.speed-.5)<1e-12);

% Duplicados en discontinuidades: conservar todos los picos instantaneos.
a=s; a.iabc=ss([0;.5;.5;.5;1],[1 0 0;1 0 0;20 0 0;1 0 0;1 0 0]);
r=br_evaluar(a,c,K);
assert(r.valid&&r.metrics.current_peak(1)==20&&~r.feasible);
% Una discontinuidad en v no se debe convertir en rampa de duracion .5.
a=s; a.v=ss([0;.5;.5;1],[0;0;10;10]);
r=br_evaluar(a,c,K);
assert(r.valid&&abs(r.components.speed-.5)<1e-12);
assert(abs(r.metrics.t_acquire-.5)<1e-12&&r.feasible);

% I2t/RMS se evalua por fase; los limites son independientes del pico.
cc=c; cc.limits.current_rms=[.9 NaN NaN];
r=br_evaluar(s,cc,K); assert(~r.feasible&&r.violations.current_rms(1)>0);
cc=c; cc.limits.current_i2t=[.9 NaN NaN];
r=br_evaluar(s,cc,K); assert(~r.feasible&&r.violations.current_i2t(1)>0);

fprintf('prueba_metricas: todos los casos sinteticos han pasado.\n');
end

function [c,s,K]=fixture()
c.eval=struct('x_start',0,'length',10,'v_target',10,'speed_band_abs',.2,...
    'speed_band_rel',0,'settle_hold',.1,'deadline_fraction',.5,...
    'hold_to_end',true,'time_limit',NaN);
c.limits=struct('current_peak',[10 10 10],'current_rms',[NaN NaN NaN],...
    'current_i2t',[NaN NaN NaN],'voltage_dq',10,'overspeed',11,...
    'acceleration',NaN,'current_abs_tolerance',0,'voltage_abs_tolerance',0);
c.cost.scales=struct('v',10,'i',10,'u',10);
c.cost.weights=struct('speed',1,'terminal',1,'id',0,'iq',0,'effort',.05,...
    'slew',.001,'gains',.2);
c.gains=struct('theory',ones(1,6),'lower_factor',.8,'upper_factor',1.2,'active',true(1,6));
c.logging.interpolation=struct('vref','previous','idref','previous','iqref','previous');
K=ones(1,6);
s=struct();
s.x=ss([0;.2;.5;1],[0;2;5;10]);
s.v=ss([0;1],[10;10]);
s.iabc=ss([0;1],[1 -.5 -.5;1 -.5 -.5]);
s.vdq_apl=ss([0;1],[2 0;2 0]);
s.vdq_pre=ss([0;1],[2 0;2 0]);
end

function s=ss(t,y)
s=struct('t',t,'y',y);
end
