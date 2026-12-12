function cfg=Configuracion()
% CONFIGURACION Opciones del RRT basico y de la conexion con ROBOGUIDE.
% Todas las posiciones del mapa estan expresadas en milimetros y UFRAME 3.
% max_iteraciones limita la busqueda para evitar un bucle infinito.
% paso_mm es la longitud maxima de una rama; goal_bias es la probabilidad
% de muestrear directamente la meta. La semilla hace la ruta reproducible.
% descenso_mm y holgura_cnt_mm pertenecen al protocolo existente OMPLCONT.
cfg=struct('algoritmo','RRT','max_iteraciones',12000,'paso_mm',30, ...
    'goal_bias',.15,'semilla',19,'descenso_mm',40,'holgura_cnt_mm',10, ...
    'terminacion','FINE');
% Prueba EXCLUSIVA de ROBOGUIDE: bajar inicio, meta y piso de viaje 140 mm.
% Mantener el descenso de la garra en 30 mm. No usar con el robot fisico.
cfg.pruebaBajarRuta_mm=140;
% SNPX del controlador virtual local; direccionRegistros=1 mapea R[n] a %Rn.
cfg.red=struct('robotIP','192.168.1.100','puerto',18245,'direccionRegistros',200);
end
