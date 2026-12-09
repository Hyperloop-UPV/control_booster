function graficar_ensayos(factores,magnitudes,titulos,unidades,resultados,parametro)
for n = 1:numel(magnitudes)
    figure
    hold on
    for i = 1:numel(factores)
        resultado = resultados{i};
        datos = resultado.logsout;
        senal = getElement(datos,magnitudes{n});
        t = senal.Values.Time;
        y = senal.Values.Data;
        nombre = sprintf('%.0f%%',factores(i)*100);
        plot(t,y,'DisplayName',nombre)
    end
    titulo_completo = sprintf('%s - Variacion de %s',titulos{n},parametro);
    title(titulo_completo)
    xlabel('Tiempo (s)')
    ylabel(unidades{n})
    legend('show')
    grid on
    hold off
end
end