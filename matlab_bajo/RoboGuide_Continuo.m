function RoboGuide_Continuo(io,archivoMAT,maxCiclos,parametros)
% ROBOGUIDE_CONTINUO Intercambia rutas RRT con el TP OMPLCONT (protocolo 21).
% Se envia la ruta completa; OMPLCONT confirma cada viaje antes del siguiente.
% La accion 1 pide CLOSEGRIPER; la accion 2 pide OPENGRIPER; 0 no actua.
mov=parametros.movimiento;
if ~isfield(mov,'maxPuntosContinuos'), mov.maxPuntosContinuos=50; end
validateattributes(mov.maxPuntosContinuos,{'numeric'},{'scalar','integer','>=',1,'<=',50});
protocolo=io.leer(165);
if protocolo~=21
    error('main:Protocolo', ...
        ['R[165] leido por SNPX devuelve %d; OMPLCONT requiere 21. ', ...
         'Si R[165] muestra 21 en el TP, revisar el mapeo SNPX de registros. ', ...
         'Cargar e iniciar RoboGuide_TP/OMPLCONT.ls (protocolo 21). ', ...
         'OMPLPNT usa Comunicacion(''realtime'').'],protocolo);
end
if io.leer(166)~=0 || io.leer(167)~=0 || io.leer(170)~=0
    error('main:Sesion','Reiniciar OMPLCONT desde el principio antes de una sesion nueva.');
end

e=RRT_Reactivo('cargar',archivoMAT,parametros);
% La posicion inicial se mide en el controlador; no se supone que el robot
% empieza exactamente en el punto de inicio del archivo .mat.
inicio=e.inicio; meta=e.meta;
pose=io.pose(); actual=pose(1:3);
cierre=onCleanup(@() cancelarAlSalir(io));
secuencia=0;
% Si el TCP quedo bajo la cota de viaje, salir verticalmente antes del RRT.
% Se conserva la orientacion actual y no se ejecuta ninguna accion de garra.
if actual(3)<e.zMinTCP_mesa_mm
    [actual,secuencia]=elevarInicio(io,e,actual,secuencia,archivoMAT,parametros,mov);
end
RRT_Reactivo('validar_inicio',e,actual);
regresoInicial=norm(actual-inicio)>3 || ~RRT_Reactivo('libre',e,actual,inicio);
recoger=~regresoInicial; fase=1;
if regresoInicial, fase=2; end
completados=0; firmaFallida=[];
fprintf('OMPLCONT: FINE entre puntos; maximo %d puntos por ruta. FINE en extremos y cancelacion.\n',mov.maxPuntosContinuos);
while completados<maxCiclos
    % Releer el mapa permite reaccionar a un escenario actualizado.
    e=RRT_Reactivo('cargar',archivoMAT,parametros);
    if ~isequal(e.inicio,inicio) || ~isequal(e.meta,meta)
        inicio=e.inicio; meta=e.meta;
        pose=io.pose(); actual=pose(1:3);
        fprintf('Escenario %d: nuevo inicio [%g %g %g], meta [%g %g %g]; recalcular desde el TCP.\n',e.id,inicio,meta);
    end
    if recoger && (norm(actual-inicio)>3 || ~RRT_Reactivo('libre',e,actual,inicio))
        regresoInicial=true; recoger=false; fase=2;
    end
    if isequal(firmaFallida,e.firma), pause(.1); continue; end
    aproximacionCorta=regresoInicial && norm(actual-inicio)<=mov.holgura_cnt_mm ...
        && RRT_Reactivo('libre',e,actual,inicio);
    preparacion=[];
    if regresoInicial && ~aproximacionCorta
        try
            preparacion=prepararArranque(e,actual,mov.holgura_cnt_mm);
        catch problema
            if ~strcmp(problema.identifier,'RRT_Reactivo:SinRuta'), rethrow(problema); end
            fprintf('ESPERANDO: %s\n',problema.message);
            firmaFallida=e.firma; continue;
        end
    end
    if ~isempty(preparacion)
        % Primero llegar a una posicion desde la cual se pueda planificar.
        nueva=[actual;preparacion]; destino=preparacion;
        accion=0;
        fprintf('Preparacion inicial CNT: TCP [%.3f %.3f %.3f] -> [%g %g %g] mm.\n',actual,preparacion);
    elseif recoger || aproximacionCorta
        % En el inicio se permite cerrar la garra solo tras llegar a el.
        if ~RRT_Reactivo('libre',e,actual,inicio)
            regresoInicial=true; recoger=false; fase=2; continue;
        end
        nueva=[actual;inicio]; destino=inicio;
        accion=double(recoger);
    else
        % Planificar con RRT simple hacia la meta o de vuelta al inicio.
        if fase==1, destino=meta; else, destino=inicio; end
        accion=0;
        if ~regresoInicial
            if fase==1, accion=2; elseif completados+1<maxCiclos, accion=1; end
        end
        try
            nueva=planificarContinuo(e,actual,destino,fase,mov.holgura_cnt_mm);
        catch problema
            if strcmp(problema.identifier,'RRT_Reactivo:MapaActualizado')
                fprintf('Escenario actualizado durante la busqueda; recalcular con el mapa actual.\n');
                firmaFallida=[]; continue;
            end
            if ~strcmp(problema.identifier,'RRT_Reactivo:SinRuta'), rethrow(problema); end
            fprintf('ESPERANDO: %s\n',problema.message);
            firmaFallida=e.firma; continue;
        end
    end
    if accion>0 && ~descensoLibre(e,destino,mov.descenso_mm)
        fprintf('ESPERANDO: descenso bloqueado en el extremo.\n');
        firmaFallida=e.firma; continue;
    end
    puntos=nueva(2:end,:);
    if isempty(puntos), puntos=destino; end
    if size(puntos,1)>mov.maxPuntosContinuos
        error('main:CapacidadContinua','Ruta de %d puntos; OMPLCONT permite %d. Aumentar paso_mm o simplificar el escenario.', ...
            size(puntos,1),mov.maxPuntosContinuos);
    end
    reciente=RRT_Reactivo('cargar',archivoMAT,parametros);
    if ~isequal(reciente.firma,e.firma), continue; end
    firmaFallida=[];
    [secuencia,publicado]=cargarRuta(io,puntos,fase,accion,secuencia,e,archivoMAT,parametros,mov);
    if ~publicado, continue; end
    [actual,resultado]=esperarRuta(io,secuencia,destino,accion,e,archivoMAT,parametros,mov);
    if resultado==2
        fprintf('Ruta cancelada; recalcular desde TCP [%.3f %.3f %.3f] mm.\n',actual);
        if recoger && norm(actual-inicio)>3
            regresoInicial=true; recoger=false; fase=2;
        end
        continue;
    end
    if ~isempty(preparacion), continue; end
    if recoger
        recoger=false; fase=1;
    elseif regresoInicial
        regresoInicial=false; recoger=true; fase=1;
    elseif fase==1
        fase=2;
    else
        completados=completados+1; fase=1;
    end
end
end

function [actual,secuencia]=elevarInicio(io,e,actual,secuencia,archivoMAT,parametros,mov)
% Elevar verticalmente un inicio bajo solo tras comprobar toda la salida.
% Si el mapa no representa esta celda, no se debe usar para mover el robot.
if actual(3)<e.zMinTCP_mesa_mm-40
    error('Mesa:InicioBajo', ...
        'TCP Z=%.3f mm demasiado bajo para elevar automaticamente.',actual(3));
end
% Relajar la cota solo para comprobar este segmento vertical de salida.
% La comprobacion del obstaculo incluye el cuerpo de la garra de 130 mm.
temporal=e; temporal.zMinTCP_mesa_mm=actual(3);
destino=round([actual(1:2),e.zMinTCP_mesa_mm+10]);
if ~RRT_Reactivo('libre',temporal,actual,destino)
    error('Mesa:SalidaBloqueada', ...
        'La elevacion vertical inicial intercepta un obstaculo.');
end
fprintf('Elevar TCP antes de planificar: [%.3f %.3f %.3f] -> [%d %d %d] mm.\n', ...
    actual,destino);
[secuencia,publicado]=cargarRuta(io,destino,2,0,secuencia,e,archivoMAT,parametros,mov);
if ~publicado
    error('Mesa:MapaActualizado','El mapa cambio antes de elevar el TCP.');
end
[actual,resultado]=esperarRuta(io,secuencia,destino,0,e,archivoMAT,parametros,mov);
if resultado~=1
    error('Mesa:ElevacionCancelada','La elevacion inicial fue cancelada.');
end
end

function punto=prepararArranque(e,actual,holgura)
% Escoger un punto de preparacion cuando el TCP esta lejos del inicio.
punto=[];
if all(actual>=holgura-1e-3 & actual<=e.limites-holgura+1e-3), return; end
minimo=ceil(holgura)*ones(1,3); maximo=floor(e.limites-holgura);
if any(minimo>maximo)
    error('RRT_Reactivo:SinRuta','El mapa no tiene espacio interior para la holgura CNT configurada.');
end
punto=max(minimo,min(round(actual),maximo));
if ~RRT_Reactivo('libre',e,actual,punto)
    error('RRT_Reactivo:SinRuta','Acceso inicial a la zona CNT bloqueado para la garra; cambiar mapa o reposicionar el TCP y reiniciar main.');
end
end

function [ruta,detalle]=planificarContinuo(e,actual,destino,fase,holgura)
% Invocar el RRT sencillo y mostrar la ruta que se enviara a OMPLCONT.
[ruta,detalle]=RRT_Reactivo('planificar_continuo',e,actual,destino,fase,holgura,false);
RRT_Reactivo('dibujar',e,ruta,detalle,fase);
end

function [secuencia,publicado]=cargarRuta(io,puntos,fase,accion,secuencia,e,archivoMAT,parametros,mov)
% Escribir coordenadas y metadatos SNPX; publicar la secuencia al final.
% R[175] contiene la accion de garra, pero no mueve por si solo el CAD.
publicado=false;
validateattributes(puntos,{'numeric'},{'2d','ncols',3,'integer','>=',-32768,'<=',32767});
comprobarEspera(io,secuencia);
io.pose(); % La consulta valida tambien la orientacion.
io.escribir(180,0); io.escribir(182,0);
xyz=reshape(puntos.',1,[]);
for j=1:numel(xyz), io.escribir(j,xyz(j)); end
io.escribir(168,fase); io.escribir(174,size(puntos,1));
io.escribir(175,accion); io.escribir(176,mov.descenso_mm);
reciente=RRT_Reactivo('cargar',archivoMAT,parametros);
if ~isequal(reciente.firma,e.firma), return; end
comprobarEspera(io,secuencia);
io.pose(); % La consulta valida tambien la orientacion.
secuencia=mod(secuencia,30000)+1;
io.escribir(166,secuencia);
publicado=true;
end

function [actual,resultado]=esperarRuta(io,secuencia,destino,accion,e,archivoMAT,parametros,mov)
% Esperar ACK del TP; autorizar la garra solo al final y con descenso libre.
reloj=tic; revisar=tic; cancelar=false; autorizado=false;
while true
    if io.leer(165)~=21 || io.leer(166)~=secuencia
        error('main:Sesion','OMPLCONT reiniciado o protocolo alterado durante la ruta.');
    end
    estado=io.leer(181);
    if io.leer(167)==secuencia
        estado=io.leer(181); % RESULT se confirma despues de observar el ACK.
        if io.leer(170)~=0 || ~ismember(estado,[1,2])
            error('main:Sesion','ACK de ruta sin confirmacion de parada.');
        end
        pose=io.pose(); actual=pose(1:3); resultado=estado;
        if resultado==1 && (norm(actual-destino)>3 || (accion>0 && ~autorizado))
            error('main:Posicion','Ruta finalizada sin llegada medida o sin autorizacion de garra.');
        end
        return;
    end
    if ~cancelar && estado~=4 && (toc(revisar)>=.05 || estado==3)
        reciente=RRT_Reactivo('cargar',archivoMAT,parametros); revisar=tic;
        cancelar=~isequal(reciente.firma,e.firma);
        if cancelar
            io.escribir(180,1);
            fprintf('Mapa actualizado: cancelar ruta pendiente y esperar el TCP detenido.\n');
        end
    end
    if estado==3 && accion>0 && ~cancelar && ~autorizado
        reciente=RRT_Reactivo('cargar',archivoMAT,parametros);
        if ~isequal(reciente.firma,e.firma) || ~descensoLibre(reciente,destino,mov.descenso_mm)
            cancelar=true; io.escribir(180,1);
        else
            io.escribir(182,secuencia); autorizado=true;
            if accion==1
                fprintf('Garra: cierre autorizado; OMPLCONT debe llamar CLOSEGRIPER.\n');
            elseif accion==2
                fprintf('Garra: apertura autorizada; OMPLCONT debe llamar OPENGRIPER.\n');
            end
        end
    end
    if toc(reloj)>300, error('main:Espera','OMPLCONT no confirma parada en 300 s; revisar alarmas.'); end
    pause(.01);
end
end

function comprobarEspera(io,secuencia)
% No sobrescribir registros mientras el TP procesa una ruta anterior.
if io.leer(165)~=21 || io.leer(166)~=secuencia || io.leer(167)~=secuencia || io.leer(170)~=0
    error('main:Sesion','OMPLCONT no esta esperando: no sobrescribir la ruta activa.');
end
end

function ok=descensoLibre(e,punto,offset)
% Comprobar el pequeño descenso del TP antes de abrir o cerrar la garra.
ok=RRT_Reactivo('libre',e,punto,punto-[0,0,offset]);
end

function cancelarAlSalir(io)
% Si MATLAB termina con una ruta activa, pedir cancelacion al controlador.
try
    if io.leer(165)==21 && (io.leer(170)~=0 || io.leer(166)~=io.leer(167)) && io.leer(181)~=4
        io.escribir(180,1);
    end
catch
    % Una desconexion impide enviar CANCEL; el extremo no autoriza la garra.
end
end
