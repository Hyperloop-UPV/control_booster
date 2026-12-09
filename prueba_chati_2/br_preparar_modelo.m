function [cfg, report] = br_preparar_modelo(cfg)
% BR_PREPARAR_MODELO Instrumenta una COPIA de PROTOTIPO1(4).slx.
% No ejecuta la planta, no sustituye las LUT y no da por validada su fisica.
% Las ediciones se localizan por SID de la version adjunta. Si han cambiado,
% se detiene: no conectar por semejanza de nombres ni suponer otras rutas.
% Requiere MATLAB + Simulink + soporte MATLAB Function (incluido Simulink).
assert(exist('load_system','file')~=0,'BR:Simulink','Se necesita Simulink.');
assert(exist(cfg.model.source,'file')==2,'BR:Source','No existe el SLX origen.');
if ~isfolder(cfg.model.work_dir), mkdir(cfg.model.work_dir); end
mdl=cfg.model.name;
assert(isvarname(mdl),'BR:ModelName','model.name debe ser identificador MATLAB.');
dst=fullfile(cfg.model.work_dir,[mdl '.slx']);
assert(~strcmp(cfg.model.source,dst),'BR:Original','La copia no puede ser el original.');
assert(~bdIsLoaded(mdl),'BR:OpenModel','Cierra primero el modelo de trabajo.');
if exist(dst,'file')==2
    error('BR:ExistingCopy','Ya existe %s. Usa otra work_dir o archiva la copia anterior.',dst);
end
copyfile(cfg.model.source,dst);
load_system(dst); load_system('simulink');
cfg.model.prepared_path=dst;
report=struct('source',cfg.model.source,'copy',dst,'changes',{{}},'warnings',{{}});
% Verificar que se trata de la arquitectura inspeccionada.
for sid=[1 4 7 10 29 33 55 228 254 269 272 273 274 200 174]
    b=localSID(mdl,sid); assert(~isempty(b),'BR:SID','Falta SID %d.',sid);
end
% Bloquear callbacks que podrian sobrescribir los parametros de cada ensayo.
for callback={'InitFcn','StartFcn','PreLoadFcn','PostLoadFcn'}
    value=get_param(mdl,callback{1});
    assert(isempty(strtrim(value)),'BR:Callback', ...
        'El modelo contiene %s. Integra su configuracion en cfg antes de instrumentar.',callback{1});
end
% Corregir solo el typo observado en la transformada Clarke.
chart=localChart(localSID(mdl,121));
code=chart.Script;
if contains(code,'i_bheta=') && contains(code,'[i_alpha; i_beta; i0]')
    chart.Script=strrep(code,'[i_alpha; i_beta; i0]','[i_alpha; i_bheta; i0]');
    report.changes{end+1}='Corregido i_beta no definido en Clarke (copia).';
end
% Tablas reales por variables: ejes verificados en las conexiones del adjunto.
if localOpt(cfg.model,'parameterize_luts',false)
    set_param(localSID(mdl,200),'Table','BR_FORCE_TABLE', ...
        'BreakpointsForDimension1','BR_FORCE_FP','BreakpointsForDimension2','BR_FORCE_I', ...
        'BreakpointsForDimension3','BR_FORCE_PHASE','DiagnosticForOutOfRangeInput','Error');
    set_param(localSID(mdl,174),'Table','BR_DRAG_TABLE', ...
        'BreakpointsForDimension1','BR_DRAG_V','BreakpointsForDimension2','BR_DRAG_GAP', ...
        'DiagnosticForOutOfRangeInput','Error');
    report.changes{end+1}='LUT parametrizadas; entradas fuera del dominio producen error explicito.';
end
set_param(localSID(mdl,157),'Value','BR_GEOMETRY_DENOMINATOR');
% Mantener exactamente pi*mod(x/denominador,2); la definicion geometrica queda
% pendiente de confirmar, no convertir sin mas 0.096 en periodo electrico.
% Iniciales mecanicas: no confundir origen contador con posicion absoluta.
set_param(localSID(mdl,142),'InitialCondition','v0');
set_param(localSID(mdl,143),'InitialCondition','x0_model');
% Escala fisica del TAMURA y conversion nominal independiente: si se usa
% eps_ia/b/c, no cancelarlo al convertir despues el voltaje a amperios.
for j=1:3
    letters='abc'; c=letters(j);
    set_param(localSID(mdl,245+j),'Gain',sprintf('K_i%c*(1+eps_i%c)',c,c));
end
for sid=[232 237 240]
    set_param(localSID(mdl,sid),'SampleTime','Ts_corriente');
end
set_param(localSID(mdl,264),'SampleTime','Ts_velocidad');
% Discretizacion optativa: no afirmar que ganancias continuas ya estan validadas.
if localOpt(cfg.model,'discretize',false)
    for sid=[29 33 55]
        Ts='Ts_corriente'; if sid==55, Ts='Ts_velocidad'; end
        set_param(localSID(mdl,sid),'Controller','PI','TimeDomain','Discrete-time', ...
            'SampleTime',Ts,'IntegratorMethod','Backward Euler','UseKiTs','off');
    end
    report.changes{end+1}='PI discretizados con Euler atras; ganancias continuas por segundo.';
else
    report.warnings{end+1}='PI conservan tiempo continuo: discretizacion y margenes pendientes.';
end
% Parametrizar limites existentes; datos fisicos deben rellenarse en cfg.
set_param(localSID(mdl,30),'UpperLimit','BR_VDQ_LIMIT','LowerLimit','-BR_VDQ_LIMIT');
set_param(localSID(mdl,34),'UpperLimit','BR_VDQ_LIMIT','LowerLimit','-BR_VDQ_LIMIT');
set_param(localSID(mdl,56),'UpperLimit','BR_IQ_MAX','LowerLimit','BR_IQ_MIN');
lim=localSID(mdl,48); parent=get_param(lim,'Parent'); pos=get_param(lim,'Position');
% Sustituir en COPIA el limitador con Vmax=424.3 fijo por un subsistema
% equivalente parametrizado. Conservamos los dos puertos entrada y uno salida.
localReplaceLimiter(lim,pos);
report.changes{end+1}='Limites dq simetricos y limitacion vectorial parametrizada BR_VDQ_LIMIT.';
% Logging anterior a TODOS los limitadores individuales de tension.
piSys=localSID(mdl,16);
pre=add_block('simulink/Signal Routing/Mux',[piSys '/BR_VDQ_PRE'],'Inputs','2', ...
    'Position',[420 100 425 170]);
localConnect(piSys,localPort(localSID(mdl,29),'Outport',1),localPort(pre,'Inport',1));
localConnect(piSys,localPort(localSID(mdl,33),'Outport',1),localPort(pre,'Inport',2));
localLog(pre,1,'BR_vdq_pre'); localTerm(piSys,pre,1,'BR_pre_terminator');
localLog(lim,1,'BR_vdq_apl');
% Construir las conexiones faltantes de los filtros existentes.
filters=localSID(mdl,269); localBuildFilters(mdl,filters);
report.changes{end+1}='Conectados FIR, IIR y alfa-beta en paralelo con selector 0..3.';
% Bloques de fallos temporales despues de reconstruccion/filtrado de medidas.
est=localSID(mdl,7);
faultI=[est '/BR_FALLOS_CORRIENTE']; faultV=[est '/BR_FALLOS_VELOCIDAD'];
localFault(faultI,3,'Ts_corriente','BR_FI',localOpt(cfg.model,'fault_max_samples',4096));
localFault(faultV,1,'Ts_velocidad','BR_FV',localOpt(cfg.model,'fault_max_samples',4096));
if localOpt(cfg.model,'connect_measured',true)
    localConnect(est,localPort(localSID(mdl,8),'Outport',1),localPort(localSID(mdl,228),'Inport',1));
    localConnect(est,localPort(localSID(mdl,228),'Outport',1),localPort(faultI,'Inport',1));
    localConnect(est,localPort(faultI,'Outport',1),localPort(localSID(mdl,9),'Inport',1));
    localConnect(est,localPort(localSID(mdl,218),'Outport',1),localPort(localSID(mdl,254),'Inport',1));
    localConnect(est,localPort(localSID(mdl,254),'Outport',1),localPort(filters,'Inport',2));
    localConnect(est,localPort(localSID(mdl,254),'Outport',2),localPort(filters,'Inport',1));
    localConnect(est,localPort(filters,'Outport',1),localPort(faultV,'Inport',1));
    localConnect(est,localPort(faultV,'Outport',1),localPort(localSID(mdl,213),'Inport',1));
    localConnect(est,localPort(localSID(mdl,254),'Outport',1),localPort(localSID(mdl,214),'Inport',1));
    localConnect(mdl,localPort(localSID(mdl,10),'Outport',3),localPort(est,'Inport',2));
    localConnect(mdl,localPort(est,'Outport',3),localPort(localSID(mdl,1),'Inport',3));
    report.changes{end+1}='FOC recibe corriente reconstruida y velocidad seleccionada con fallos.';
else
    report.warnings{end+1}='connect_measured=false: sensores y fallos no afectan al controlador.';
end
% Diagnostico dq REAL: misma transformada, corrientes de planta y angulo real.
% No conecta al controlador. La estimacion angular queda para fase posterior.
dq=[mdl '/BR_DQ_REAL']; add_block(localSID(mdl,49),dq,'Position',[600 350 740 430]);
localConnect(mdl,localPort(localSID(mdl,4),'Outport',2),localPort(dq,'Inport',1));
localConnect(mdl,localPort(localSID(mdl,4),'Outport',3),localPort(dq,'Inport',2));
localLog(dq,1,'BR_iq'); localLog(dq,2,'BR_id');
for p=1:2, localTerm(mdl,dq,p,sprintf('BR_dqterm%d',p)); end
% La LUT de fuerza debe usar la fase de corrientes REALES de planta, aunque
% el FOC controle con corrientes medidas. Usar la fase medida falsearia los
% efectos del sensor tambien en la planta fisica.
phase=add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/BR_FASE_REAL']);
ch=localChart(phase); ch.Script=sprintf('function y=phase(u)\n%%#codegen\ny=mod(atan2(u(2),u(1)),2*pi);\nend\n');
localConnect(mdl,localPort(dq,'Outport',3),localPort(phase,'Inport',1));
localConnect(mdl,localPort(phase,'Outport',1),localPort(localSID(mdl,4),'Inport',2));
report.changes{end+1}='LUT de fuerza recibe fase de corrientes reales, independiente de errores del sensor.';
% Error angular deliberado para sensibilidad; no sustituye el estimador.
angle=add_block('simulink/Math Operations/Sum',[mdl '/BR_angulo_control'], 'Inputs','++');
angleBias=add_block('simulink/Sources/Constant',[mdl '/BR_error_angular'],'Value','BR_THETA_ERROR');
localConnect(mdl,localPort(localSID(mdl,4),'Outport',3),localPort(angle,'Inport',1));
localConnect(mdl,localPort(angleBias,'Outport',1),localPort(angle,'Inport',2));
localConnect(mdl,localPort(angle,'Outport',1),localPort(localSID(mdl,1),'Inport',2));
localLog(angleBias,1,'BR_theta_error');
report.changes{end+1}='Error angular BR_THETA_ERROR solo en controlador, nominal cero.';
% Todos los observables conservan su malla original de logging.
localLog(localSID(mdl,10),1,'BR_a'); localLog(localSID(mdl,10),2,'BR_v');
localLog(localSID(mdl,10),3,'BR_x'); localLog(localSID(mdl,4),1,'BR_f');
localLog(localSID(mdl,4),2,'BR_iabc'); localLog(localSID(mdl,13),1,'BR_vref');
localLog(localSID(mdl,13),2,'BR_idref'); localLog(localSID(mdl,56),1,'BR_iqref');
localLog(faultV,1,'BR_vmed');
% Tracking opcional del valor limitado realmente aplicado a cada eje.
if localOpt(cfg.model,'antiwindup',false)
    localTracking(mdl,lim);
    report.changes{end+1}='Antiwindup mediante tracking de dq limitado e iq limitado.';
else
    report.warnings{end+1}='Antiwindup desactivado; no confundir saturacion externa con antiwindup.';
end
% Terminar al abandonar el tramo activo; StopTime sigue siendo el horizonte
% maximo para casos que nunca llegan. El solver registra la muestra del cruce;
% br_evaluar interpola la frontera espacial utilizando esa muestra.
if localOpt(cfg.model,'stop_at_exit',true)
    stopX=add_block('simulink/Sources/Constant',[mdl '/BR_fin_recorrido'], ...
        'Value','BR_X_END');
    reached=add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        [mdl '/BR_salida_alcanzada'],'Operator','>=');
    stop=add_block('simulink/Sinks/Stop Simulation',[mdl '/BR_parar_al_salir']);
    localConnect(mdl,localPort(localSID(mdl,10),'Outport',3),localPort(reached,'Inport',1));
    localConnect(mdl,localPort(stopX,'Outport',1),localPort(reached,'Inport',2));
    localConnect(mdl,localPort(reached,'Outport',1),localPort(stop,'Inport',1));
    report.changes{end+1}='Parada al cruzar x_start+length; StopTime limita casos que no llegan.';
end
% Variables de ruido independientes entre fases y reproducibles entre ensayos.
for j=1:3
    sid=[232 237 240]; set_param(localSID(mdl,sid(j)),'Seed',sprintf('BR_SEED_I%d',j));
end
set_param(localSID(mdl,268),'Seed','BR_SEED_SICK');
set_param(mdl,'SignalLogging','on','SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
report.warnings{end+1}='Angulo del controlador ideal + BR_THETA_ERROR; estimador angular pendiente.';
report.warnings{end+1}='LUT fuerza/drag son provisionales. Revisar modelos fisicos antes de ready_confirmed.';
report.warnings{end+1}='No hay modelo de inversor conmutado: vdq_apl es orden limitada equivalente.';
set_param(mdl,'UserData',struct('BR_instrumented',true,'source',cfg.model.source, ...
    'version','1.0','report',report,'instr_config',localInstrumentation(cfg.model)), ...
    'UserDataPersistent','on');
if isfield(cfg.model,'extra_prepare') && ~isempty(cfg.model.extra_prepare)
    cfg.model.extra_prepare(mdl,cfg);
end
save_system(mdl,dst);
end

function path=localSID(mdl,sid)
path=Simulink.ID.getFullName(sprintf('%s:%d',mdl,sid));
end
function c=localChart(path)
if isnumeric(path), path=getfullname(path); end
r=sfroot; c=r.find('-isa','Stateflow.EMChart','Path',path);
assert(numel(c)==1,'BR:Chart','No se identifica MATLAB Function: %s',path);
end
function h=localPort(block,type,k)
p=get_param(block,'PortHandles'); h=p.(type); h=h(k);
end
function localConnect(sys,src,dst)
line=get_param(dst,'Line');
if line~=-1
    old=get_param(line,'SrcPortHandle');
    if old==src, return; end
    % Eliminar solo la rama destinada a dst, no otras salidas de la fuente.
    delete_line(sys,old,dst);
end
add_line(sys,src,dst,'autorouting','on');
end
function localLog(block,p,name)
h=localPort(block,'Outport',p);
set_param(h,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name, ...
    'DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
end
function localTerm(sys,b,p,name)
t=add_block('simulink/Sinks/Terminator',[sys '/' name]);
localConnect(sys,localPort(b,'Outport',p),localPort(t,'Inport',1));
end
function value=localOpt(s,f,default)
if isfield(s,f), value=s.(f); else, value=default; end
end
function localReplaceLimiter(path,pos)
% Conservar conexiones externas con registro previo de extremos.
p=get_param(path,'PortHandles'); par=get_param(path,'Parent');
src=zeros(1,2); dst=[];
for j=1:2, src(j)=get_param(get_param(p.Inport(j),'Line'),'SrcPortHandle'); end
line=get_param(p.Outport(1),'Line'); if line~=-1, dst=get_param(line,'DstPortHandle'); end
% Borrar ramas completas antes del bloque: evita extremos colgantes ocupados
% en versiones donde delete_block conserva segmentos graficos de la linea.
for j=1:2, delete_line(par,src(j),p.Inport(j)); end
for j=1:numel(dst), delete_line(par,p.Outport(1),dst(j)); end
delete_block(path);
add_block('simulink/Ports & Subsystems/Subsystem',path,'Position',pos);
Simulink.SubSystem.deleteContents(path);
a=add_block('simulink/Sources/In1',[path '/vd'],'Port','1');
b=add_block('simulink/Sources/In1',[path '/vq'],'Port','2');
c=add_block('simulink/Sources/Constant',[path '/Vmax'],'Value','BR_VDQ_LIMIT');
f=add_block('simulink/User-Defined Functions/MATLAB Function',[path '/Limiter']);
chart=localChart(f); chart.Script=sprintf(['function y=limit(vd,vq,Vmax)\n' ...
    '%%#codegen\nu=hypot(vd,vq);\nk=min(1,Vmax/max(u,eps));\ny=[k*vd;k*vq];\nend\n']);
z=add_block('simulink/Sinks/Out1',[path '/dq'],'Port','1');
localConnect(path,localPort(a,'Outport',1),localPort(f,'Inport',1));
localConnect(path,localPort(b,'Outport',1),localPort(f,'Inport',2));
localConnect(path,localPort(c,'Outport',1),localPort(f,'Inport',3));
localConnect(path,localPort(f,'Outport',1),localPort(z,'Inport',1));
for j=1:2, add_line(par,src(j),localPort(path,'Inport',j),'autorouting','on'); end
for j=1:numel(dst), add_line(par,localPort(path,'Outport',1),dst(j),'autorouting','on'); end
end
function localBuildFilters(mdl,path)
inRaw=localSID(mdl,270); out=localSID(mdl,271);
inX=add_block('simulink/Sources/In1',[path '/BR_pos_med'],'Port','2');
Ts=add_block('simulink/Sources/Constant',[path '/BR_Ts'],'Value','Ts_velocidad');
sel=add_block('simulink/Sources/Constant',[path '/BR_selector'],'Value','modo_filtro_sick');
sw=add_block('simulink/Signal Routing/Multiport Switch',[path '/BR_select'], ...
    'Inputs','4','DataPortOrder','Zero-based contiguous');
fir=localSID(mdl,272); iir=localSID(mdl,273); ab=localSID(mdl,274);
localConnect(path,localPort(inRaw,'Outport',1),localPort(fir,'Inport',1));
localConnect(path,localPort(inRaw,'Outport',1),localPort(iir,'Inport',1));
localConnect(path,localPort(inX,'Outport',1),localPort(ab,'Inport',1));
localConnect(path,localPort(Ts,'Outport',1),localPort(ab,'Inport',2));
localConnect(path,localPort(sel,'Outport',1),localPort(sw,'Inport',1));
sources={inRaw,fir,iir,ab}; ports=[1 1 1 2];
for k=1:4, localConnect(path,localPort(sources{k},'Outport',ports(k)),localPort(sw,'Inport',k+1)); end
localConnect(path,localPort(sw,'Outport',1),localPort(out,'Inport',1));
% MATLAB Function se hereda discreto de POS muestreada; Ts/alpha/beta constantes.
localTerm(path,ab,1,'BR_ab_pos_diag');
end
function localFault(path,n,Ts,varName,buffer)
assert(buffer>=2 && buffer==fix(buffer),'BR:Buffer','fault_max_samples debe ser entero >=2.');
add_block('simulink/Ports & Subsystems/Subsystem',path); Simulink.SubSystem.deleteContents(path);
u=add_block('simulink/Sources/In1',[path '/u']);
zoh=add_block('simulink/Discrete/Zero-Order Hold',[path '/leer'],'SampleTime',Ts);
t=add_block('simulink/Sources/Digital Clock',[path '/t'],'SampleTime',Ts);
s=add_block('simulink/Sources/Constant',[path '/spec'],'Value',varName);
ts=add_block('simulink/Sources/Constant',[path '/Ts'],'Value',Ts);
f=add_block('simulink/User-Defined Functions/MATLAB Function',[path '/fallos']);
y=add_block('simulink/Sinks/Out1',[path '/y']);
c=localChart(f);
c.Script=sprintf(['function y=fallos(u,t,p,Ts)\n%%#codegen\n' ...
 '%% Filas: bias,scale,dropout,stuck,delay. Columnas start,end,mag1,mag2,mag3.\n' ...
 'persistent hist idx prev held was init\n' ...
 'if isempty(init)\n hist=zeros(%d,%d); idx=1; prev=zeros(%d,1); held=prev; was=false; init=false;\nend\n' ...
 'u=reshape(u,%d,1);\nif ~init\n for j=1:%d, hist(:,j)=u; end\n prev=u; held=u; init=true;\nend\n' ...
 'hist(:,idx)=u; y=u;\na=(t>=p(:,1)) & (t<p(:,2));\n' ...
 'if a(5)\n d=ceil(max(0,p(5,3))/Ts); q=mod(idx-1-d,%d)+1; y=hist(:,q);\nend\n' ...
 'if a(2), y=y.*p(2,3:%d)''; end\nif a(1), y=y+p(1,3:%d)''; end\n' ...
 'if a(4) && ~was, held=prev; end\nif a(4), y=held; end\n' ...
 'if a(3), y=p(3,3:%d)''; end\n' ...
 'was=a(4); prev=y; idx=mod(idx,%d)+1;\nend\n'], ...
 n,buffer,n,n,buffer,buffer,n+2,n+2,n+2,buffer);
localConnect(path,localPort(u,'Outport',1),localPort(zoh,'Inport',1));
localConnect(path,localPort(zoh,'Outport',1),localPort(f,'Inport',1));
localConnect(path,localPort(t,'Outport',1),localPort(f,'Inport',2));
localConnect(path,localPort(s,'Outport',1),localPort(f,'Inport',3));
localConnect(path,localPort(ts,'Outport',1),localPort(f,'Inport',4));
localConnect(path,localPort(f,'Outport',1),localPort(y,'Inport',1));
end
function localTracking(mdl,lim)
ctrl=localSID(mdl,1); piSys=localSID(mdl,16); rev=localSID(mdl,44);
% Transmitir dq limitado al tracking de ambos integradores.
y=add_block('simulink/Sinks/Out1',[rev '/BR_dq_tracking'],'Port','2');
localConnect(rev,localPort(lim,'Outport',1),localPort(y,'Inport',1));
d=add_block('simulink/Signal Routing/Demux',[ctrl '/BR_demux_track'],'Outputs','2');
localConnect(ctrl,localPort(rev,'Outport',2),localPort(d,'Inport',1));
for j=1:2
    p=add_block('simulink/Sources/In1',[piSys sprintf('/BR_track%d',j)],'Port',num2str(j+2));
    sid=[29 33]; g={'BR_KT_D','BR_KT_Q'};
    set_param(localSID(mdl,sid(j)),'TrackingMode','on','Kt',g{j});
    localConnect(piSys,localPort(p,'Outport',1),localPort(localSID(mdl,sid(j)),'Inport',2));
    localConnect(ctrl,localPort(d,'Outport',j),localPort(piSys,'Inport',j+2));
end
set_param(localSID(mdl,55),'TrackingMode','on','Kt','BR_KT_V');
localConnect(ctrl,localPort(localSID(mdl,56),'Outport',1),localPort(localSID(mdl,55),'Inport',2));
end

function a=localInstrumentation(model)
a=struct('discretize',localOpt(model,'discretize',false), ...
    'stop_at_exit',localOpt(model,'stop_at_exit',true), ...
    'antiwindup',localOpt(model,'antiwindup',false), ...
    'connect_measured',localOpt(model,'connect_measured',true), ...
    'parameterize_luts',localOpt(model,'parameterize_luts',false), ...
    'fault_max_samples',localOpt(model,'fault_max_samples',4096), ...
    'tracking_multiplier',localOpt(model,'tracking_multiplier',1), ...
    'extra_prepare','');
if isfield(model,'extra_prepare') && ~isempty(model.extra_prepare)
    a.extra_prepare=func2str(model.extra_prepare);
end
end
