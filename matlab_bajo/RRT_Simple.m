function [ruta,detalle] = RRT_Simple(e,inicio,meta,fase,holgura,dibujar)
% RRT_SIMPLE Arbol RRT elemental en XYZ de UFRAME 3, expresado en mm.
% En cada intento: escoger un objetivo, buscar el nodo mas cercano, avanzar
% hasta paso_mm y conservar la rama solo si el segmento completo esta libre.
% Cada nodo guarda un unico padre. No hay RRT*, rewiring ni librerias externas.
if nargin<6, dibujar=true; end
if nargin<5, holgura=0; end
cfg=e.planificador.configuracion;
% OMPLCONT usa FINE: no se necesita holgura adicional por terminacion CNT.
if strcmp(cfg.terminacion,'FINE'), holgura=0; end
inicio=reshape(double(inicio),1,3);
meta=reshape(double(meta),1,3);
% FANUC recibe destinos enteros en registros; rechazar una meta no entera.
if any(~isfinite([inicio meta])) || any(meta~=round(meta))
    error('RRT_Reactivo:Datos','Inicio y meta deben ser XYZ finitos; meta entera.');
end
% Se conserva un milimetro para el redondeo de comandos FANUC.
reserva=holgura+1;
emin=e; emin.margen=e.margen+reserva;
if ~RRT_Reactivo('libre',emin,inicio,inicio) || ...
        ~RRT_Reactivo('libre',emin,meta,meta)
    error('RRT_Reactivo:SinRuta','Inicio o meta interceptan un obstaculo con la reserva.');
end
if any(meta<reserva | meta>e.limites-reserva) || ...
        any(inicio<-1e-3 | inicio>e.limites+1e-3)
    error('RRT_Reactivo:SinRuta','Inicio/meta fuera del volumen permitido.');
end
if norm(inicio-meta)<1e-6
    % Caso trivial: ya se esta en el destino.
    ruta=[inicio;meta]; detalle=struct('arbol',[],'conexiones',[], ...
        'busquedas',0,'segundos',0,'algorithm','RRT simple'); return;
end
% Semilla fija: repetir el mismo escenario produce el mismo arbol.
estado=rng; restaurar=onCleanup(@() rng(estado));
rng(double(cfg.semilla)+double(e.id)+double(fase),'twister');
maxN=cfg.max_iteraciones+2;
% nodos(k,:) es la posicion XYZ; padres(k) indica de que nodo salio.
nodos=zeros(maxN,3); padres=zeros(maxN,1);
nodos(1,:)=inicio; cantidad=1; fin=0;
ticInicio=tic;
for intento=1:cfg.max_iteraciones
    % El 15 % de las veces se intenta crecer hacia la meta; el resto se
    % toma una muestra uniforme del volumen permitido por el mapa.
    if rand<cfg.goal_bias
        objetivo=meta;
    else
        objetivo=1+rand(1,3).*(e.limites-2);
        % En la prueba de -140 mm, buscar puntos de viaje en la banda baja.
        % El punto inicial real puede estar mas alto y se conecta con RRT.
        if isfield(e,'zTechoPrueba_mm') && ...
                e.zTechoPrueba_mm<e.limites(3)
            objetivo(3)=e.zMinTCP_mesa_mm+rand* ...
                (e.zTechoPrueba_mm-e.zMinTCP_mesa_mm);
        end
    end
    distancias=sum((nodos(1:cantidad,:)-objetivo).^2,2);
    % La distancia cuadrada evita calcular una raiz para cada candidato.
    [~,cercano]=min(distancias);
    direccion=objetivo-nodos(cercano,:);
    distancia=norm(direccion);
    if distancia<1e-9, continue; end
    nuevo=round(nodos(cercano,:)+direccion/distancia* ...
        min(distancia,cfg.paso_mm));
    % Limitar el nuevo nodo al volumen y revisar toda la arista, no solo
    % su extremo. 'libre' incluye la garra y los obstaculos del mapa.
    nuevo=max(reserva,min(e.limites-reserva,nuevo));
    if isequal(nuevo,nodos(cercano,:)) || ...
            ~RRT_Reactivo('libre',emin,nodos(cercano,:),nuevo)
        continue;
    end
    cantidad=cantidad+1; nodos(cantidad,:)=nuevo; padres(cantidad)=cercano;
    % Al poder conectar la meta con una arista libre termina la busqueda.
    if norm(nuevo-meta)<=cfg.paso_mm && ...
            RRT_Reactivo('libre',emin,nuevo,meta)
        cantidad=cantidad+1; nodos(cantidad,:)=meta;
        padres(cantidad)=cantidad-1; fin=cantidad; break;
    end
end
if fin==0
    error('RRT_Reactivo:SinRuta', ...
        'RRT simple no encontro ruta en %d iteraciones; cambiar semilla, paso o mapa.', ...
        cfg.max_iteraciones);
end
indices=fin;
% Seguir los padres en sentido inverso para recuperar inicio -> meta.
while indices(1)~=1, indices=[padres(indices(1));indices]; end %#ok<AGROW>
ruta=nodos(indices,:);
% Si el arbol produjo mas de 50 comandos, quitar puntos intermedios solo
% cuando el segmento directo tambien haya pasado la comprobacion. Este
% acortamiento es solo para respetar la capacidad de OMPLCONT.
if size(ruta,1)-1>50
    corta=ruta(1,:); i=1;
    while i<size(ruta,1)
        j=size(ruta,1);
        while j>i+1 && ~RRT_Reactivo('libre',emin,ruta(i,:),ruta(j,:))
            j=j-1;
        end
        corta(end+1,:)=ruta(j,:); %#ok<AGROW>
        i=j;
    end
    ruta=corta;
end
if size(ruta,1)-1>50
    error('RRT_Reactivo:SinRuta','Ruta de %d comandos: OMPLCONT admite 50.',size(ruta,1)-1);
end
for k=2:size(ruta,1)
    % Ultima comprobacion de cada segmento que se enviara al controlador.
    if ~RRT_Reactivo('libre',emin,ruta(k-1,:),ruta(k,:))
        error('RRT_Reactivo:SinRuta','Fallo de validacion final del segmento.');
    end
end
arbol=repmat(struct('vertex',[0 0 0],'parentIndex',0),1,cantidad);
% Datos del arbol usados solamente para dibujar la busqueda.
for k=1:cantidad
    arbol(k).vertex=nodos(k,:); arbol(k).parentIndex=padres(k);
end
detalle=struct('arbol',arbol, ...
    'conexiones',[(2:cantidad).' padres(2:cantidad)], ...
    'busquedas',1,'segundos',toc(ticInicio),'algorithm','RRT simple', ...
    'iteraciones',intento,'nodos',cantidad,'holgura_cnt_mm',holgura);
fprintf('RRT simple: %d intentos, %d nodos, %d puntos, %.3f s.\n', ...
    intento,cantidad,size(ruta,1)-1,detalle.segundos);
if dibujar, RRT_Reactivo('dibujar',e,ruta,detalle,fase); end
end
