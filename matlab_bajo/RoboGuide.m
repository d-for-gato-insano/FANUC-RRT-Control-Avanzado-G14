function RoboGuide(parametros,modo,~,robotIP,puerto,archivoMAT,maxCiclos)
% ROBOGUIDE Transporte SNPX del ejemplo para hablar con el controlador.
% El RRT esta en RRT_Simple.m; aqui solo se envian posiciones y se leen
% confirmaciones del TP. IP y puerto se toman de Configuracion.m.
% 'continuo' usa OMPLCONT; 'realtime' conserva el modo anterior por bloques.
carpeta=parametros.carpetaAlgoritmo;
red=parametros.red;
% Validar y fijar el mapeo para toda esta sesion.
DireccionRegistro(182,red.direccionRegistros);
if nargin<2, modo='continuo'; end
if ~((ischar(modo) || (isstring(modo) && isscalar(modo))) ...
        && any(strcmpi(modo,{'continuo','realtime','diagnostico'})))
    error('main:Modo','Usar Comunicacion(), Comunicacion(''realtime'') o Comunicacion(''diagnostico'').');
end
if nargin<4 || isempty(robotIP), robotIP=red.robotIP; end
if nargin<5 || isempty(puerto), puerto=red.puerto; end
% Esta variante cambia la altura de los destinos para una simulacion.
% Impedir su uso accidental con el controlador fisico.
bajada=0;
if isfield(parametros,'planificador') && ...
        isfield(parametros.planificador.configuracion,'pruebaBajarRuta_mm')
    bajada=parametros.planificador.configuracion.pruebaBajarRuta_mm;
end
if bajada>0 && ~any(strcmpi(char(robotIP),{'192.168.1.100','localhost'}))
    error('Prueba140:SoloSimulacion', ...
        'La prueba de -%d mm solo se permite en ROBOGUIDE (127.0.0.1).',bajada);
end
if nargin<6 || isempty(archivoMAT), archivoMAT=fullfile(carpeta,'entorno_realtime.mat'); end
if nargin<7, maxCiclos=Inf; end
validateattributes(puerto,{'numeric'},{'scalar','integer','>=',1,'<=',65535});
validateattributes(maxCiclos,{'numeric'},{'scalar','positive'});
if isfinite(maxCiclos) && maxCiclos~=fix(maxCiclos)
    error('main:Ciclos','El limite debe ser entero o Inf.');
end
mov=parametros.movimiento;
validateattributes(mov.bloqueMax,{'numeric'},{'scalar','integer','>=',1,'<=',4});
validateattributes(mov.descenso_mm,{'numeric'},{'scalar','integer','>=',1,'<=',50});
validateattributes(mov.holgura_cnt_mm,{'numeric'},{'scalar','finite','positive'});
diagnostico=strcmpi(modo,'diagnostico');
if ~diagnostico, RRT_Reactivo('cargar',archivoMAT,parametros); end
if ~diagnostico && isfield(parametros,'herramienta')
    g=parametros.herramienta;
    if g.longitud_mm==0
        fprintf('Garra: diametro %.1f mm, radio %.1f mm; proteccion lateral.\n', ...
            g.diametro_mm,g.radio_mm);
    else
        fprintf('Garra: diametro %.1f mm, longitud %.1f mm (%s).\n', ...
            g.diametro_mm,g.longitud_mm,g.modelo);
    end
end
if diagnostico
    fprintf('Diagnostico SNPX: %s:%d.\n',robotIP,puerto);
    fprintf('Carpeta del algoritmo: %s\n',carpeta);
else
    fprintf('Conexion RoboGuide SNPX: %s:%d.\n',robotIP,puerto);
end
fprintf('Mapeo SNPX: R[1] -> %%R%d; R[165] -> %%R%d; R[182] -> %%R%d.\n', ...
    red.direccionRegistros,DireccionRegistro(165,red.direccionRegistros), ...
    DireccionRegistro(182,red.direccionRegistros));
socketTCP = tcpclient(robotIP, puerto, 'Timeout', 10, 'ConnectTimeout', 10);
% onCleanup cierra el socket tambien si MATLAB detecta un error.
cierre = onCleanup(@() delete(socketTCP));
cliente=struct('socket',socketTCP,'direccionRegistros',red.direccionRegistros, ...
    'direccionPosicion',parametros.comunicacion.direccionPosicion);
etapa='INIT, antes de leer los mapeos';
try
    respuesta = intercambiar(cliente, zeros(1,56,'uint8'));
    if respuesta(1) ~= 1
        error('main:Init', 'Respuesta INIT inesperada: %d.', respuesta(1));
    end
    etapa='comprobacion inicial SNPX';
    respuesta = intercambiar(cliente, mensajeLectura(0));
    if enteroLE(respuesta(48:49), false) ~= 256
        error('main:Conexion', 'Fallo la comprobacion inicial SNPX.');
    end
    if diagnostico
        etapa='lectura de registros de control';
        fprintf('Registros de control leidos por SNPX (int16 sin escala):\n');
        for registro=[165,166,167,170,180,181,182]
            valor=leerRegistro(cliente,registro);
            direccion=DireccionRegistro(registro,cliente.direccionRegistros);
            fprintf('  R[%d] (SNPX %%R%d) = %d\n',registro,direccion,valor);
            if registro==165
                if valor==21
                    fprintf('  Protocolo continuo 21 recibido; coincide con OMPLCONT.\n');
                elseif valor==22
                    fprintf('  Protocolo por bloques 22 recibido; corresponde a OMPLPNT.\n');
                elseif ismember(valor,[13,14])
                    fprintf('  TP anterior: cargar la version W180 P0 R-90 (21 continuo / 22 bloques).\n');
                else
                    fprintf('  Protocolo no reconocido. Comparar con R[165] del TP y revisar el mapeo SNPX.\n');
                end
            end
        end
        fprintf('Diagnostico terminado: conexion y registros correctos.\n');
    elseif strcmpi(modo,'continuo')
        io=struct('leer',@(r) leerRegistro(cliente,r), ...
            'escribir',@(r,v) escribirVerificado(cliente,r,v,false), ...
            'pose',@() leerPose(cliente));
        RoboGuide_Continuo(io,archivoMAT,maxCiclos,parametros);
    else
        vigilarReactivo(cliente,archivoMAT,maxCiclos,parametros);
    end
catch problema
    delete(cierre); % Cerrar este socket antes de devolver el error a MATLAB.
    if diagnostico, fprintf(2,'Fallo en %s (%s:%d).\n',etapa,robotIP,puerto); end
    rethrow(problema);
end
end

function vigilarReactivo(cliente,archivoMAT,maxCiclos,parametros)
% Modo legado por bloques para OMPLPNT; el uso normal es OMPLCONT.
protocolo=leerRegistro(cliente,165);
if protocolo~=22
    error('main:Protocolo', ...
        ['R[165] leido por SNPX devuelve %d; OMPLPNT requiere 22. ', ...
         'Comparar con R[165] del TP y revisar el mapeo SNPX si difieren. ', ...
         'Cargar e iniciar el nuevo OMPLPNT.ls (protocolo 22).'],protocolo);
end
if leerRegistro(cliente,166)~=0 || leerRegistro(cliente,167)~=0 || leerRegistro(cliente,170)~=0
    error('main:Sesion','Reiniciar OMPLPNT desde el principio antes de una sesion nueva.');
end
e=RRT_Reactivo('cargar',archivoMAT,parametros);
inicio=e.inicio; meta=e.meta; actual=inicio; mov=parametros.movimiento;
if ~RRT_Reactivo('libre',e,actual,actual)
    error('main:Inicio','Inicio dentro de un obstaculo/margen. No se autoriza el primer punto.');
end
if ~descensoLibre(e,inicio,mov.descenso_mm)
    error('main:Descenso','Descenso inicial de %d mm fuera del espacio libre. Revisar Z de aproximacion.',mov.descenso_mm);
end
pose=leerPose(cliente);
actual=pose(1:3);
RRT_Reactivo('validar_inicio',e,actual);
regresoInicial=norm(actual-inicio)>3 || ~RRT_Reactivo('libre',e,actual,inicio);
fase=1; secuencia=0; completados=0;
firmaAnterior=[]; ruta=[]; aviso='';
if regresoInicial
    fase=2;
    fprintf('Regreso inicial: TCP [%.3f %.3f %.3f] -> inicio [%d %d %d] mm.\n',actual,inicio);
else
    [secuencia,actual]=recogerInicio(cliente,actual,inicio,secuencia,archivoMAT,parametros);
end
fprintf('Bloques de hasta %d puntos; descenso %d mm. Ctrl+C termina la sesion MATLAB.\n',mov.bloqueMax,mov.descenso_mm);
while completados<maxCiclos
    e=RRT_Reactivo('cargar',archivoMAT,parametros);
    verificarExtremos(e,inicio,meta);
    if ~isequal(e.firma,firmaAnterior)
        fprintf('Escenario %d v%d\n',e.id,e.version);
        firmaAnterior=e.firma;
        ruta=[]; % Todo cambio geometrico exige un nuevo plan y grafico.
        aviso='';
    end
    if fase==1, destino=meta; else, destino=inicio; end
    if isequal(actual,destino)
        if regresoInicial
            [secuencia,actual]=recogerInicio(cliente,actual,inicio,secuencia,archivoMAT,parametros);
            regresoInicial=false; fase=1; ruta=[]; continue;
        end
        if fase==2
            completados=completados+1;
            if completados>=maxCiclos, break; end
        end
        fase=3-fase; ruta=[]; continue;
    end
    if ~isempty(ruta) && ~RRT_Reactivo('libre',e,actual,ruta(1,:))
        ruta=[];
    end
    if isempty(ruta)
        try
            nueva=RRT_Reactivo('planificar',e,actual,destino,fase,true);
        catch problema
            if strcmp(problema.identifier,'RRT_Reactivo:MapaActualizado')
                ruta=[]; continue;
            end
            if ~strcmp(problema.identifier,'RRT_Reactivo:SinRuta'), rethrow(problema); end
            if ~strcmp(aviso,problema.message)
                fprintf('ESPERANDO: %s\n',problema.message); aviso=problema.message;
            end
            pause(0.5); continue;
        end
        reciente=RRT_Reactivo('cargar',archivoMAT,parametros);
        if ~isequal(reciente.firma,e.firma)
            continue;
        end
        ruta=nueva(2:end,:);
        aviso='';
    end
    e=RRT_Reactivo('cargar',archivoMAT,parametros);
    if ~isequal(e.firma,firmaAnterior), ruta=[]; continue; end
    cantidad=min(mov.bloqueMax,size(ruta,1));
    while cantidad>1 && ~RRT_Reactivo('bloque_libre',e,actual,ruta(1:cantidad,:),mov.holgura_cnt_mm)
        cantidad=cantidad-1;
    end
    puntos=ruta(1:cantidad,:); accion=0;
    if ~regresoInicial && isequal(puntos(end,:),destino)
        if fase==1, accion=2; elseif completados+1<maxCiclos, accion=1; end
    end
    if accion>0 && ~descensoLibre(e,puntos(end,:),mov.descenso_mm)
        if ~strcmp(aviso,'descenso')
            fprintf('ESPERANDO: descenso de %d mm bloqueado en el extremo.\n',mov.descenso_mm);
            aviso='descenso';
        end
        pause(0.5); continue;
    end
    [secuencia,publicado]=enviarBloque(cliente,actual,puntos,fase,accion,secuencia,e,archivoMAT,parametros);
    if ~publicado, ruta=[]; continue; end
    actual=esperarBloque(cliente,secuencia,puntos(end,:),archivoMAT);
    ruta(1:cantidad,:)=[];
end
end

function [secuencia,actual] = recogerInicio(cliente,actual,inicio,secuencia,archivoMAT,parametros)
% Llegar al inicio antes de comenzar un ciclo por bloques.
publicado=false;
while ~publicado
    e=RRT_Reactivo('cargar',archivoMAT,parametros);
    verificarExtremos(e,inicio,meta);
    if ~RRT_Reactivo('libre',e,actual,inicio)
        error('main:InicioActual','El acceso al inicio cambio; reiniciar main para planificar el regreso con el nuevo mapa.');
    end
    if ~descensoLibre(e,inicio,parametros.movimiento.descenso_mm)
        error('main:Descenso','El descenso inicial ya no esta libre; no se autoriza la recogida.');
    end
    [secuencia,publicado]=enviarBloque(cliente,actual,inicio,1,1,secuencia,e,archivoMAT,parametros);
end
actual=esperarBloque(cliente,secuencia,inicio,archivoMAT);
end

function verificarExtremos(e,inicio,meta)
% Comprobar que los extremos del mapa pertenecen al volumen planificable.
if ~isequal(e.inicio,inicio) || ~isequal(e.meta,meta)
    error('main:Extremos','Los escenarios deben conservar inicio/meta. TP queda esperando.');
end
end

function ok = descensoLibre(e,punto,offset)
% Verificar el descenso usado para actuar sobre la garra.
ok=RRT_Reactivo('libre',e,punto,punto-[0,0,offset]);
end

function ok = validarBloque(e,actual,puntos,accion,mov)
% Revisar todos los segmentos y la accion antes de publicar un bloque.
ok=false;
if size(puntos,1)>1 && ~RRT_Reactivo('bloque_libre',e,actual,puntos,mov.holgura_cnt_mm), return; end
for j=1:size(puntos,1)
    if ~RRT_Reactivo('libre',e,actual,puntos(j,:)), return; end
    actual=puntos(j,:);
end
if accion>0 && ~descensoLibre(e,actual,mov.descenso_mm), return; end
ok=true;
end

function [secuencia,publicado] = enviarBloque(cliente,actual,puntos,fase,accion,secuencia,e,archivoMAT,parametros)
% Cargar un bloque de puntos SNPX y avisar al TP cuando esta completo.
publicado=false; mov=parametros.movimiento;
validateattributes(puntos,{'numeric'},{'2d','ncols',3,'integer','>=',-32768,'<=',32767});
if ~validarBloque(e,actual,puntos,accion,mov), return; end
verificarEsperaBloque(cliente,secuencia);
leerPose(cliente);
xyz=reshape(puntos.',1,[]);
for j=1:numel(xyz), escribirVerificado(cliente,j,xyz(j),false); end
escribirVerificado(cliente,168,fase,false);
escribirVerificado(cliente,174,size(puntos,1),false);
escribirVerificado(cliente,175,accion,false);
escribirVerificado(cliente,176,mov.descenso_mm,false);
reciente=RRT_Reactivo('cargar',archivoMAT,parametros);
if ~isequal(reciente.firma,e.firma) || ~validarBloque(reciente,actual,puntos,accion,mov), return; end
verificarEsperaBloque(cliente,secuencia);
leerPose(cliente);
secuencia=mod(secuencia,30000)+1;
escribirVerificado(cliente,166,secuencia,false); % Publicar solo despues de XYZ y controles.
publicado=true;
leerPose(cliente);
end

function verificarEsperaBloque(cliente,secuencia)
% Evitar sobrescribir un bloque que el TP aun no ha terminado.
if leerRegistro(cliente,165)~=22 || leerRegistro(cliente,166)~=secuencia ...
        || leerRegistro(cliente,167)~=secuencia || leerRegistro(cliente,170)~=0
    error('main:Sesion','TP no esta esperando la secuencia prevista; no publicar otro bloque.');
end
end

function actual = esperarBloque(cliente,secuencia,objetivo,archivoMAT)
% Esperar la confirmacion del TP y medir la pose cartesiana final.
inicio=tic; archivo=dir(archivoMAT); aviso=false;
while true
    if leerRegistro(cliente,165)~=22 || leerRegistro(cliente,166)~=secuencia
        error('main:Sesion','TP reiniciado o protocolo alterado durante el movimiento.');
    end

    if leerRegistro(cliente,167)==secuencia
        if leerRegistro(cliente,170)~=0
            error('main:Sesion','ACK recibido sin confirmacion de espera.');
        end
        actual=[leerRegistro(cliente,171),leerRegistro(cliente,172),leerRegistro(cliente,173)];
        if ~isequal(actual,objetivo)
            error('main:Posicion','El final del bloque confirmado no coincide con el solicitado.');
        end
        leerPose(cliente);
        return;
    end
    if toc(inicio)>300
        error('main:Espera','No se confirma el bloque en 300 s. Revisar pausa/alarma TP.');
    end
    reciente=dir(archivoMAT);
    if ~aviso && (~isequal([archivo.datenum],[reciente.datenum]) || ~isequal([archivo.bytes],[reciente.bytes]))
        fprintf('Mapa actualizado; se revisara al confirmar el bloque en movimiento.\n');
        aviso=true;
    end
    pause(0.05);
end
end

function pose = leerPose(cliente)
% Consulta puntual para validar inicio, orientacion y llegada. Sin registro ni grafica.
msg=mensajeLectura(cliente.direccionPosicion);
msg(47:48)=wordLE(50);
respuesta=intercambiar(cliente,msg);
if respuesta(1)~=3 || enteroLE(respuesta(5:6),false)~=100 || numel(respuesta)~=156
    error('main:Posicion','POS[3] requiere 50 WORD. Revisar el mapeo SNPX.');
end
pose=DecodificarPOS(respuesta(57:156),cliente.direccionPosicion);
ValidarOrientacionTCP(pose);
end

function escribirVerificado(cliente,registro,valor,mostrar)
% Escribir R[n] y comprobar mediante lectura que el valor llego.
anterior = leerRegistro(cliente,registro);
direccion=DireccionRegistro(registro,cliente.direccionRegistros);
intercambiar(cliente,mensajeEscritura(direccion,valor));
actual = leerRegistro(cliente,registro);
if actual ~= valor
    error('main:Verificacion','R[%d]: se leyo %d, se esperaba %d.', ...
        registro,actual,valor);
end
if mostrar, fprintf('R[%d] = %d OK (antes %d)\n',registro,actual,anterior); end
end

function msg = mensajeBase()
% Cabecera de 56 bytes requerida por el intercambio SNPX.
msg = zeros(1,56,'uint8');
msg([1,3,10,18,31,32,37,38,41,42]) = uint8([2,6,1,1,6,192,16,14,1,1]);
end

function msg = mensajeLectura(direccion)
% Formar solicitud SNPX para leer una palabra del controlador.
msg = mensajeBase();
msg(43) = 4; % READ_SYS_MEMORY
msg(44) = 8; % WORD %R (mapeado a R del robot)
if direccion > 0
    msg(45:46) = wordLE(direccion-1);
end
msg(47) = 1;
end

function msg = mensajeEscritura(direccion, valor)
% Formar solicitud SNPX para escribir una palabra del controlador.
msg = mensajeBase();
msg([5,10,18,31,32,43,49,50,51,52,55]) = ...
    uint8([2,2,2,9,128,2,1,1,7,8,1]);
msg(53:54) = wordLE(direccion-1);
msg = [msg, wordLE(mod(double(valor),65536))];
end

function valor = leerRegistro(cliente, registro)
% Traducir R[n] a su direccion SNPX y devolver el entero de 16 bits.
direccion=DireccionRegistro(registro,cliente.direccionRegistros);
respuesta = intercambiar(cliente, mensajeLectura(direccion));
if respuesta(1) ~= 3
    error('main:Respuesta','Tipo de respuesta de lectura inesperado: %d.',respuesta(1));
end
valor = enteroLE(respuesta(45:46), true);
end

function bytes = wordLE(valor)
% Convertir un entero a dos bytes little endian.
bytes = uint8([mod(double(valor),256), floor(double(valor)/256)]);
end

function valor = enteroLE(bytes, signed)
% Reconstruir una palabra little endian, con o sin signo.
valor = double(bytes(1)) + 256*double(bytes(2));
if signed && valor >= 32768, valor = valor-65536; end
end

function respuesta = intercambiar(cliente, mensaje)
% Enviar un mensaje completo y recibir exactamente una respuesta SNPX.
write(cliente.socket, mensaje, 'uint8');
respuesta = recibirExacto(cliente,56);
longitud = enteroLE(respuesta(5:6),false);
if longitud > 4096
    error('main:Trama','Longitud SNPX inesperada: %d.',longitud);
end
if longitud > 0
    respuesta = [respuesta, recibirExacto(cliente,longitud)];
end
end

function bytes = recibirExacto(cliente, cantidad)
% Acumular bytes hasta completar la respuesta o agotar el tiempo.
socketTCP=cliente.socket;
bytes = zeros(1,0,'uint8');
inicio = tic;
while numel(bytes) < cantidad
    disponibles = socketTCP.NumBytesAvailable;
    if disponibles > 0
        fragmento = read(socketTCP,min(disponibles,cantidad-numel(bytes)),'uint8');
        bytes = [bytes, reshape(fragmento,1,[])]; %#ok<AGROW>
    else
        if toc(inicio) >= socketTCP.Timeout
            error('main:Timeout', ...
                ['Respuesta SNPX incompleta (%d/%d bytes). ', ...
                 'Si aparece PRIO-096, cerrar otros clientes SNPX ', ...
                 'y liberar las conexiones del controlador antes de reintentar.'], ...
                numel(bytes),cantidad);
        end
        pause(0.01);
    end
end
end

function direccion = DireccionRegistro(registro,direccionInicial)
% R[n] -> direccion WORD SNPX. POS[3] usa su direccion absoluta propia.
validateattributes(direccionInicial,{'numeric'}, ...
    {'scalar','real','finite','integer','>=',1,'<=',65536});
validateattributes(registro,{'numeric'}, ...
    {'scalar','real','finite','integer','>=',1,'<=',65537-direccionInicial});
direccion=double(direccionInicial)+double(registro)-1;
end

function pose = DecodificarPOS(datos,direccion)
% Leer la pose cartesiana puntual de POS[3]; no captura articulaciones.
% FANUC B-83284EN-2/05 sections 55.3.3 and 55.3.5; POS is read only.
if nargin<2, direccion=10001; end
validateattributes(datos,{'uint8'},{'vector','numel',100});
datos=reshape(datos,1,100);
pose=flotantes(datos(1:24));
validc=entero(datos(51:52));
uf=entero(datos(91:92)); ut=entero(datos(93:94));
if validc~=1 || uf~=3 || ~ismember(ut,[1,-1,15])
    error('main:Posicion', ...
        ['POS[3] en %%R%d: recibidos VALIDC=%d, UF=%d, UT=%d. ', ...
         'Se requiere VALIDC=1, UF=3 y UT=1 o marcador de herramienta seleccionada (-1/15). ', ...
         'Mantener UTOOL 1 en el TP; revisar mapeo si los valores no coinciden.'], ...
        direccion,validc,uf,ut);
end
if any(~isfinite(pose))
    error('main:Posicion', ...
        'POS[3] en %%R%d: VALIDC=%d, UF=%d, UT=%d; XYZ/WPR contiene valores no finitos.', ...
        direccion,validc,uf,ut);
end
end

function valores=flotantes(bytes)
% Interpretar grupos de cuatro bytes como numeros float del controlador.
valores=typecast(uint8(bytes),'single');
[~,~,orden]=computer;
if orden=='B', valores=swapbytes(valores); end
valores=reshape(double(valores),1,[]);
end

function valor=entero(bytes)
% Interpretar un entero del paquete de pose.
valor=double(palabras(bytes));
end

function valores=palabras(bytes)
% Separar una secuencia de bytes en palabras de 16 bits.
valores=typecast(uint8(bytes),'int16');
[~,~,orden]=computer;
if orden=='B', valores=swapbytes(valores); end
end

function error_deg=ValidarOrientacionTCP(pose)
% El RRT solo cambia XYZ; exigir la orientacion prevista por OMPLCONT.
validateattributes(pose,{'numeric'},{'real','finite','vector','numel',6});
cfg=struct('wpr_deg',[180 0 -90],'tolerancia_deg',2);
medida=TransformacionWPR(reshape(double(pose),1,6));
objetivo=TransformacionWPR([0 0 0 cfg.wpr_deg]);
c=(trace(objetivo(1:3,1:3)'*medida(1:3,1:3))-1)/2;
error_deg=rad2deg(acos(max(-1,min(1,c))));
if error_deg>cfg.tolerancia_deg
    error('main:OrientacionTCP', ...
        ['TCP WPR=[%.3f %.3f %.3f] deg; se requiere [180 0 -90] ', ...
         '(error angular %.3f deg, tolerancia %.1f). ', ...
         'Preparar esa orientacion en una zona despejada antes de iniciar main. ', ...
         'El planificador XYZ no autoriza un giro inicial sin planificar.'], ...
         pose(4),pose(5),pose(6),error_deg,cfg.tolerancia_deg);
end
end

function T = TransformacionWPR(pose)
% FANUC [X Y Z W P R] mm/deg -> transformacion homogenea en metros.
% Convencion de orientacion: Rz(R)*Ry(P)*Rx(W).
validateattributes(pose,{'numeric'},{'real','finite','vector','numel',6});
pose=reshape(double(pose),1,6);
w=deg2rad(pose(4)); p=deg2rad(pose(5)); r=deg2rad(pose(6));
Rx=[1 0 0;0 cos(w) -sin(w);0 sin(w) cos(w)];
Ry=[cos(p) 0 sin(p);0 1 0;-sin(p) 0 cos(p)];
Rz=[cos(r) -sin(r) 0;sin(r) cos(r) 0;0 0 1];
T=[Rz*Ry*Rx,pose(1:3)'/1000;0 0 0 1];
end
