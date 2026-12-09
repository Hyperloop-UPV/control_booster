function [result_R,result_INDUC,result_masa,result_ang,result_vel] = estudio(R_nominal,INDUC,m,ang_elec_inicial,vel_inicial,factores_R,factores_INDUC,factores_m,variaciones_angulo,factores_velocidad)
result_R = cell(numel(factores_R),1);
result_INDUC = cell(numel(factores_INDUC),1);
result_masa = cell(numel(factores_m),1);
result_ang = cell(numel(variaciones_angulo),1);
result_vel = cell(numel(factores_velocidad),1);

for k = 1:numel(factores_R)
    R_ensayo = factores_R(k)*R_nominal;
    simIn = Simulink.SimulationInput('PROTOTIPO1');
    simIn = setVariable(simIn,'Resistencia',R_ensayo);
    resultado = sim(simIn);
    result_R{k} = resultado;
end
for k = 1:numel(factores_INDUC)
    INDUC_ensayo = factores_INDUC(k)*INDUC;
    simIn = Simulink.SimulationInput('PROTOTIPO1');
    simIn = setVariable(simIn,'Inductancia',INDUC_ensayo);
    resultado = sim(simIn);
    result_INDUC{k} = resultado;
end
for k = 1:numel(factores_m)
    m_ensayo = factores_m(k)*m;
    simIn = Simulink.SimulationInput('PROTOTIPO1');
    simIn = setVariable(simIn,'Masa',m_ensayo);
    resultado = sim(simIn);
    result_masa{k} = resultado;
end
for k = 1:numel(variaciones_angulo)
    ang_ensayo = variaciones_angulo(k)+ang_elec_inicial;
    simIn = Simulink.SimulationInput('PROTOTIPO1');
    simIn = setVariable(simIn,'angulo',ang_ensayo);
    resultado = sim(simIn);
    result_ang{k} = resultado;
end
for k = 1:numel(factores_velocidad)
    vel_ensayo = factores_velocidad(k)*vel_inicial;
    simIn = Simulink.SimulationInput('PROTOTIPO1');
    simIn = setVariable(simIn,'velocidad',vel_ensayo);
    resultado = sim(simIn);
    result_vel{k} = resultado;
end
end