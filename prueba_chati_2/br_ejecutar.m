function out=br_ejecutar(cfg,mode)
%BR_EJECUTAR Campana limitada y reproducible de PI + filtros + robustez.
% out=br_ejecutar(cfg,'plan') no simula ni requiere las LUT.
% cfg=br_ejecutar(cfg,'preparar') devuelve configuracion de copia instrumentada.
% out=br_ejecutar(cfg,'buscar') ejecuta etapas, checkpoints y validacion IID.
% Los candidatos se comparan con los MISMOS escenarios dentro de cada etapa.
% La seleccion queda CONGELADA antes del IID: no se usa ese test para elegir.
if nargin<2,mode='plan';end
if strcmpi(mode,'plan'),out=br_planificar(cfg);br_validar_config(cfg,false);return,end
if strcmpi(mode,'preparar'),[out,~]=br_preparar_modelo(cfg);return,end
assert(strcmpi(mode,'buscar'),'Modo desconocido. Use plan, preparar o buscar.');
if cfg.model.discretize
    for f={'vdq_pre','vdq_apl','iqref'},cfg.logging.interpolation.(f{1})='previous';end
end
br_validar_config(cfg,true);
plan=br_planificar(cfg);
if plan.total>cfg.execution.max_simulations
    error('br:planBudget','Ajuste el plan o el limite antes de ejecutar.');
end
if strcmp(cfg.execution.mode,'simulink')
    if ~isfile(cfg.model.prepared_path),[cfg,~]=br_preparar_modelo(cfg);end
    br_auditar_modelo(cfg,true);
end
folder=fullfile(cfg.execution.output_dir,'campana');
if ~cfg.execution.resume&&isfolder(folder)
    folder=fullfile(cfg.execution.output_dir,['campana_' datestr(now,'yyyymmdd_HHMMSS_FFF')]);
end
if ~isfolder(folder),mkdir(folder);end
manifest=localManifest(cfg);
mf=fullfile(folder,'manifest.mat');
if isfile(mf)
    old=load(mf,'manifest');
    if ~isequaln(old.manifest,manifest)
        error('br:staleCache',['Configuracion, modelo o codigo cambiados. '...
            'Use output_dir nuevo o resume=false; no se reutilizan resultados antiguos.']);
    end
else
    save(mf,'manifest','-v7');
end
calls=0; hits=0; clockStart=tic;
out=struct('version',cfg.version,'mode',cfg.execution.mode,'config',cfg,...
    'folder',folder,'status','en_curso','recommended',[],'calls_new',0,'cache_hits',0);
checkpoint();
try
    % 1. Nominal: teoria exacta de cada filtro + candidatos acotados.
    C=br_candidatos(cfg,cfg.search.candidates,cfg.seed);
    Sn=br_escenarios(cfg,'nominal',1,cfg.seed+100);
    Rn=evaluateSet(C,Sn,'nominal');
    An=br_resumir(C,Rn,cfg);out.nominal=An;checkpoint();
    if all([An.invalid_count]>0)
        error('br:allInvalid','Todas las corridas nominales son invalidas. Revise registros, planta y recorrido.');
    end
    ix=localShortlist(An,cfg.search.keep_nominal,cfg.search.ensure_filter_coverage);
    Ct=C(ix);
    % 2. Robustez de entrenamiento: extremos dirigidos + combinaciones.
    St=br_escenarios(cfg,'screening',plan.n_training,cfg.seed+200);
    % Si se desea correlacion, el relleno probabilistico se hace IID.
    if strcmpi(cfg.sampling.training_method,'iid')
        Sr=br_escenarios(cfg,'iid',max(1,plan.n_training-1),cfg.seed+201);
        % Mantener nominal y limites dirigidos en St: cobertura y riesgo
        % probabilistico son analisis distintos. Este modo alterna el
        % subconjunto aleatorio al final sin cambiar extremos obligatorios.
        replace=find(strncmp({St.id},'screening_combinado_',19));
        if ~isempty(replace),St(replace)=Sr(1:numel(replace));end
    end
    Rt=evaluateSet(Ct,St,'entrenamiento');
    At=br_resumir(Ct,Rt,cfg);out.training=At;checkpoint();
    % 3. Refinamiento local: mismo conjunto St, limites respetados.
    parents=Ct([At(1:min(3,numel(At))).index]);
    Cr=br_refinar(parents,cfg,cfg.search.local_refine,cfg.seed+300);
    if ~isempty(Cr)
        Rr=evaluateSet(Cr,St,'refinado');
        Ct=[Ct(:);Cr(:)];Rt=[Rt;Rr];At=br_resumir(Ct,Rt,cfg);
    end
    out.training=At; checkpoint();
    % 4. Validacion nueva. La ranking final exige TAMBIEN todo St.
    ix=[At(1:min(cfg.search.finalists,numel(At))).index];
    Cv=Ct(ix);
    Sv=br_escenarios(cfg,cfg.sampling.training_method,cfg.search.validation,cfg.seed+400);
    Rv=evaluateSet(Cv,Sv,'validacion');
    combined=[Rt(ix,:) Rv];
    Av=br_resumir(Cv,combined,cfg);
    rec=br_recomendar(Av);
    out.finalists=Cv;out.ranking=Av;out.recommendations=rec;
    out.recommended=rec.robusta;out.validation_scenarios=Sv;
    out.training_scenarios=St;out.status='seleccion_congelada';checkpoint();
    localExport(Av,fullfile(folder,'ranking.csv'));
    % 5. Test final IID solamente de la recomendacion congelada.
    out.montecarlo=struct('status','no_ejecutado','reason','sin candidato factible o mc.n=0');
    if ~isempty(rec.robusta)&&cfg.mc.n>0
        chosen=Cv(rec.robusta.index);
        Smc=br_escenarios(cfg,'iid',cfg.mc.n,cfg.seed+500);
        Rmc=evaluateSet(chosen,Smc,'iid_final');
        failures=sum(cellfun(@(r)~r.feasible,Rmc));
        b=br_binomial(failures,numel(Smc),cfg.mc.confidence);
        out.montecarlo=struct('status','completo','candidate',chosen,'binomial',b,...
            'failure_target',cfg.mc.failure_target,'meets_target',b.upper<=cfg.mc.failure_target,...
            'summary',br_resumir(chosen,Rmc,cfg));
        [~,iwmc]=localWorst(Rmc);
        out.montecarlo.worst_trace=fullfile(folder,sprintf('iid_final_c0001_s%04d.mat',iwmc));
        % No se vuelve a escoger otra ganancia si el test fracasa.
        out.status='test_IID_completado';checkpoint();
    end
    % 6. Stress: exigir limites fisicos, informar aparte perdida de objetivo.
    out.stress=struct([]);
    if cfg.stress.enabled
        Ss=br_escenarios(cfg,'stress',plan.n_stress,cfg.seed+600);
        ns=min(cfg.stress.on_finalists,numel(Av));
        for j=1:ns
            cand=Cv(Av(j).index);
            Rs=evaluateSet(cand,Ss,sprintf('stress_%02d',j));
            [worst,iw]=localWorst(Rs);
            entry=struct('candidate',cand,'summary',br_resumir(cand,Rs,cfg),...
                'scenarios',Ss,'results',{Rs},'worst_scenario',Ss(iw),'worst_result',worst,...
                'adversarial',[],'worst_trace',fullfile(folder,sprintf('stress_%02d_c0001_s%04d.mat',j,iw)));
            if cfg.stress.adversarial_budget>0
                entry.adversarial=br_adversario(cfg,cand,Ss(iw),worst,...
                    @(cc,ss,ll)evaluateOne(cc,ss,sprintf('adversario_%02d_%s',j,ll)));
                if strcmp(entry.adversarial.worst_scenario.kind,'adversarial')
                    kk=sscanf(entry.adversarial.worst_scenario.id,'adversario_%d');
                    entry.worst_trace=fullfile(folder,sprintf('adversario_%02d_%04d.mat',j,kk));
                end
            end
            out.stress(j)=entry;checkpoint();
        end
    end
    if isempty(out.recommended)
        out.status='completo_sin_solucion_factible';
    elseif cfg.mc.n>0 && ~out.montecarlo.meets_target
        out.status='completo_cota_IID_no_satisfecha';
    else
        out.status='completo';
    end
catch ME
    out.status='interrumpido';out.error=struct('identifier',ME.identifier,'message',ME.message);
    checkpoint();
    rethrow(ME)
end
out.calls_new=calls;out.cache_hits=hits;out.elapsed=toc(clockStart);checkpoint();
fprintf('\nEstado: %s; corridas nuevas %d; recuperadas %d.\n',out.status,calls,hits);
fprintf('Resultados: %s\n',folder);
if isempty(out.recommended),fprintf('NO se exportan ganancias como recomendacion factible.\n');end

    function R=evaluateSet(candidates,scenarios,stage)
        R=cell(numel(candidates),numel(scenarios));
        for a=1:numel(candidates)
            rejected=false;
            for b=1:numel(scenarios)
                label=sprintf('%s_c%04d_s%04d',stage,a,b);
                if rejected
                    rr=br_evaluar(struct(),cfg,candidates(a).K);
                    rr.status='no_ejecutado_tras_rechazo';rr.reasons={'Otra corrida de este candidato incumplio criterios.'};
                else
                    rr=evaluateOne(candidates(a),scenarios(b),label);
                    rejected=cfg.execution.early_reject&&~rr.feasible&&...
                        ismember(stage,{'entrenamiento','refinado'});
                end
                R{a,b}=rr;
            end
        end
    end
    function r=evaluateOne(candidate,scenario,label)
        path=fullfile(folder,[label '.mat']);
        if isfile(path)&&cfg.execution.resume
            z=load(path,'record');
            if isequaln(z.record.candidate,candidate)&&isequaln(z.record.scenario,scenario)
                r=z.record.result;hits=hits+1;return
            end
            error('br:cacheMismatch','El checkpoint %s no coincide con el ensayo solicitado.',label);
        end
        if calls>=cfg.execution.max_simulations||toc(clockStart)>=cfg.execution.max_wall_seconds
            error('br:budget','Presupuesto agotado entre corridas. Checkpoints guardados; ampliar y reanudar.');
        end
        calls=calls+1;sig=struct();meta=struct();
        fprintf('[%d] %s | %s | %s\n',calls,label,candidate.id,scenario.id);
        try
            [sig,meta]=cfg.execution.runner(cfg,candidate,scenario);
            r=br_evaluar(sig,cfg,candidate.K);
        catch err
            r=br_evaluar(struct(),cfg,candidate.K);
            r.status='error_simulacion';r.reasons={err.identifier,err.message};
            meta=struct('error_identifier',err.identifier,'error_message',err.message);
        end
        record=struct('candidate',candidate,'scenario',scenario,'result',r,'meta',meta);
        if strcmp(cfg.execution.keep_traces,'all'),record.signals=sig;end
        tmp=[path '.tmp.mat'];save(tmp,'record','-v7');movefile(tmp,path,'f');
    end
    function checkpoint()
        out.calls_new=calls;out.cache_hits=hits;
        tmp=fullfile(folder,'resumen.tmp.mat');save(tmp,'out','-v7');
        movefile(tmp,fullfile(folder,'resumen.mat'),'f');
    end
end

function ix=localShortlist(A,n,coverage)
n=min(n,numel(A));ix=[];
if coverage
    modes=unique([A.filter_id]);
    for f=modes
        k=find([A.filter_id]==f,1);ix(end+1)=A(k).index; %#ok<AGROW>
        if numel(ix)>=n,break,end
    end
end
for k=1:numel(A)
    if ~ismember(A(k).index,ix),ix(end+1)=A(k).index;end %#ok<AGROW>
    if numel(ix)>=n,break,end
end
end
function manifest=localManifest(cfg)
% Igualdad de contenido completo, no hashes debiles. No conserva resultados
% si cambia algun archivo de codigo, SLX fuente o configuracion fisica.
c=cfg;
c.execution=rmfield(c.execution,intersect(fieldnames(c.execution),...
    {'resume','max_simulations','max_wall_seconds','seconds_per_run','keep_traces'}));
manifest.config=normalize(c);
root=fileparts(mfilename('fullpath'));files=dir(fullfile(root,'*.m'));
manifest.code=cell(numel(files),2);
for k=1:numel(files),manifest.code(k,:)={files(k).name,fileread(fullfile(root,files(k).name))};end
manifest.source=[];manifest.prepared=[];
if isfile(cfg.model.source),manifest.source=readBytes(cfg.model.source);end
if strcmp(cfg.execution.mode,'simulink')&&isfile(cfg.model.prepared_path)
    manifest.prepared=readBytes(cfg.model.prepared_path);
end
end
function z=normalize(z)
if isa(z,'function_handle')
    info=functions(z);
    if ~strcmp(info.type,'simple')
        error('br:callbackCache',['Para reanudacion reproducible use callbacks en archivos .m '...
            'con nombre, y sus parametros dentro de cfg, no closures anonimas.']);
    end
    code='';if isfield(info,'file')&&isfile(info.file),code=fileread(info.file);end
    z=struct('function_name',func2str(z),'source',code);
elseif isstruct(z)
    fn=fieldnames(z);
    for j=1:numel(z),for k=1:numel(fn),z(j).(fn{k})=normalize(z(j).(fn{k}));end,end
elseif iscell(z)
    for k=1:numel(z),z{k}=normalize(z{k});end
end
end
function b=readBytes(p)
f=fopen(p,'rb');assert(f>=0,'No se puede leer %s',p);cl=onCleanup(@()fclose(f)); %#ok<NASGU>
b=fread(f,Inf,'*uint8');
end
function localExport(A,path)
% CSV sencillo: un coeficiente por columna, sin serializacion ambigua.
f=fopen(path,'w');assert(f>=0,'No se puede escribir ranking');c=onCleanup(@()fclose(f)); %#ok<NASGU>
fprintf(f,'id,filtro,factible,fallos,invalidos,coste_robusto,media,CVaR,peor,distancia_teoria,fraccion_llegada,margen_I,margen_U,KD_P,KD_I,KQ_P,KQ_I,KV_P,KV_I,pareto\n');
for j=1:numel(A)
    a=A(j);fprintf(f,'%s,%d,%d,%d,%d',a.id,a.filter_id,a.feasible,a.failure_count,a.invalid_count);
    v=[a.score a.mean_cost a.cvar_cost a.worst_cost a.gain_distance a.worst_arrival_fraction a.current_margin a.voltage_margin a.K double(a.pareto)];
    fprintf(f,',%.17g',v);fprintf(f,'\n');
end
end
function [r,ix]=localWorst(R)
key=zeros(numel(R),4);
for j=1:numel(R)
    rr=R{j};knownUnsafe=isfinite(rr.metrics.safety_ok)&&~rr.metrics.safety_ok;
    key(j,:)=[knownUnsafe,~rr.feasible,rr.violation_score,rr.cost];
end
key(isnan(key))=Inf;[~,ord]=sortrows(key,[-1 -2 -3 -4]);ix=ord(1);r=R{ix};
end
