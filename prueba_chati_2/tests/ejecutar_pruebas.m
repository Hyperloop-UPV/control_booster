function ejecutar_pruebas(incluir_demo)
%EJECUTAR_PRUEBAS Solo software sintetico: NO requiere LUT ni Simulink.
if nargin<1,incluir_demo=false;end
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);addpath(fullfile(root,'tests'));
prueba_metricas();prueba_escenarios();prueba_seleccion();
if incluir_demo
    out=br_demo();assert(~strcmp(out.status,'interrumpido'));
    assert(strcmp(out.mode,'demo'));
end
fprintf('Pruebas sinteticas finalizadas; NO constituyen validacion del booster.\n');
end
