function [s,meta]=br_demo_runner(cfg,C,S)
%BR_DEMO_RUNNER Trazas artificiales para comprobar el flujo de archivos.
% No es planta reducida, no identifica motor ni simula FOC o sensor fisico.
t=(0:.002:5).';r=1;m=1;
if isfield(S.values,'Resistencia'),r=S.values.Resistencia;end
if isfield(S.values,'m'),m=S.values.m;end
tau=.18*m*r/max(.1,C.K(5));
v=cfg.eval.v_target-(cfg.eval.v_target-1)*exp(-t/tau);
amp=15+8*exp(-t/.3)*C.K(4);
I=[amp.*sin(2*pi*20*t),amp.*sin(2*pi*20*t-2*pi/3),amp.*sin(2*pi*20*t+2*pi/3)];
vmed=v+.01*sin(2*pi*137*t)/(1+C.filter_id);
for j=1:numel(S.fault)
    f=S.fault(j);active=t>=f.start&t<f.start+f.duration;
    if strcmp(f.channel,'current')
        I(active,:)=I(active,:)+f.magnitude;
    else
        v(active)=.7*v(active);vmed(active)=f.magnitude;
    end
end
x=cfg.eval.x_start+cumtrapz(t,v);
U=[10*ones(size(t)),40+12*exp(-t/.3)];
s.x=channel(t,x);s.v=channel(t,v);s.iabc=channel(t,I);
s.vdq_pre=channel(t,U);s.vdq_apl=channel(t,U);
s.vref=channel(t,cfg.eval.v_target+zeros(size(t)));s.vmed=channel(t,vmed);
s.id=channel(t,zeros(size(t)));s.idref=channel(t,zeros(size(t)));
s.iq=channel(t,amp);s.iqref=channel(t,amp);
s.a=channel(t,gradient(v,.002));
meta=struct('mode','DEMO_SINTETICA','description','Datos ficticios para software, no resultados del booster.');
end
function z=channel(t,y)
z=struct('t',t,'y',y);
end
