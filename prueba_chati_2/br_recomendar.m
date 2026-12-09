function rec=br_recomendar(A)
%BR_RECOMENDAR Alternativas entre candidatos que cumplen TODOS los ensayos.
% Sin candidatos factibles, ninguna ganancia se recomienda automaticamente.
rec=struct('robusta',[],'cercana_teoria',[],'rapida',[],'menor_esfuerzo',[],...
    'pareto',[],'status','sin_candidato_factible');
good=find([A.feasible]);
if isempty(good),return,end
rec.status='candidatos_factibles_en_escenarios_evaluados';
[~,j]=min([A(good).score]);rec.robusta=A(good(j));
[~,j]=min([A(good).gain_distance]);rec.cercana_teoria=A(good(j));
[~,j]=min([A(good).worst_arrival_fraction]);rec.rapida=A(good(j));
[~,j]=min([A(good).mean_effort]);rec.menor_esfuerzo=A(good(j));
rec.pareto=A([A.pareto]);
end
