function figs=br_graficar_ensayo(file,cfg)
%BR_GRAFICAR_ENSAYO Respuesta temporal y espacial de un caso guardado.
% figs=br_graficar_ensayo('resultados/campana/stress_01_c0001_s0002.mat',cfg)
% cfg opcional: recuperar resumen.mat de la misma carpeta.
z=load(file,'record');r=z.record;
if nargin<2
    q=load(fullfile(fileparts(file),'resumen.mat'),'out');cfg=q.out.config;
end
assert(isfield(r,'signals')&&~isempty(fieldnames(r.signals)),...
    'No hay trazas: use keep_traces=all y reproduzca el caso.');
s=r.signals;prefix='';
if strcmp(cfg.execution.mode,'demo'),prefix='DEMO SINTETICA, NO BOOSTER REAL | ';end
figs=figure('Name',[prefix r.candidate.id ' | ' r.scenario.id]);
tl=tiledlayout(2,2);title(tl,strrep([prefix r.scenario.kind ': ' r.result.status],'_',' '));
nexttile;plot(s.v.t,s.v.y,'LineWidth',1.3);hold on;
if isfield(s,'vmed'),plot(s.vmed.t,s.vmed.y);end
yline(cfg.eval.v_target,'k--');grid on;xlabel('Tiempo (s)');ylabel('Velocidad (m/s)');
title('Velocidad real y medida si disponible');
nexttile;
[tx,ix]=unique(s.x.t,'last');xx=s.x.y(ix);
ok=s.v.t>=tx(1)&s.v.t<=tx(end);
pos=interp1(tx,xx,s.v.t(ok),'linear');
plot((pos-cfg.eval.x_start)/cfg.eval.length,s.v.y(ok),'LineWidth',1.3);hold on;
band=max(cfg.eval.speed_band_abs,cfg.eval.speed_band_rel*abs(cfg.eval.v_target));
yline(cfg.eval.v_target-band,'g--');yline(cfg.eval.v_target+band,'g--');
xline(cfg.eval.deadline_fraction,'r--');grid on;
xlabel('Fraccion del recorrido util');ylabel('Velocidad real (m/s)');title('Criterio del 50%');
nexttile;plot(s.iabc.t,s.iabc.y);hold on;
lim=cfg.limits.current_peak(:);for j=1:numel(lim),yline(lim(j),'r--');yline(-lim(j),'r--');end
grid on;xlabel('Tiempo (s)');ylabel('Corrientes reales de fase (A)');title('Picos sin remuestrear');
nexttile;plot(s.vdq_pre.t,sqrt(sum(s.vdq_pre.y.^2,2)));hold on;
plot(s.vdq_apl.t,sqrt(sum(s.vdq_apl.y.^2,2)),'LineWidth',1.3);
yline(cfg.limits.voltage_dq,'r--');grid on;xlabel('Tiempo (s)');ylabel('Modulo dq (V)');
legend('Pedido','Limitado equivalente','Limite','Location','best');
end
