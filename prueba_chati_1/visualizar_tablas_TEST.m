%% Visualizacion de tablas de prueba (sin simular el motor)
carpeta = fileparts(mfilename('fullpath'));
run(fullfile(carpeta,'datos_bancada_TEST.m'));

% Fuerza en funcion de FP y fase para 40 A pico.
indice_I = find(Imax_bp==40,1);
F_40A = squeeze(FUERZA_LUT(:,indice_I,:));
figure('Name','Fuerza ficticia, 40 A');
imagesc(FP_bp,Fase_bp,F_40A.');
set(gca,'YDir','normal');
colorbar;
xlabel('Fraccion polar (0 a 2)');
ylabel('Fase de corriente (rad)');
title('FUERZA LUT, Imax=40 A, N');

% Drag equivalente en funcion de velocidad y airgap.
figure('Name','Drag ficticio');
surf(gap_bp_drag,vel_bp_drag,DRAG_LUT);
shading interp;
xlabel('Airgap (mm)');
ylabel('Velocidad (m/s)');
zlabel('Fuerza de resistencia (N)');
title('DRAG LUT de prueba');
grid on;
