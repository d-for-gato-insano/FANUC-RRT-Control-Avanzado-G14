function varargout=RRT_Reactivo(accion,varargin)
% RRT_REACTIVO Carga el mapa, revisa colisiones y dibuja el resultado.
% La busqueda de caminos esta exclusivamente en RRT_Simple.m.
% 'libre' comprueba un segmento XYZ completo y la envolvente de la garra.
switch accion
    case 'cargar'
        varargout{1}=cargar(varargin{:});
    case 'planificar'
        if numel(varargin)<5, varargin{5}=true; end
        [varargout{1:nargout}]=RRT_Simple(varargin{1:4},0,varargin{5});
    case 'planificar_continuo'
        [varargout{1:nargout}]=RRT_Simple(varargin{:});
    case 'dibujar'
        dibujarPlan(varargin{:});
    case 'libre'
        varargout{1}=libre(varargin{:});
    case 'bloque_libre'
        % Una ruta es valida solo si todos sus segmentos consecutivos lo son.
        e=varargin{1}; actual=varargin{2}; puntos=varargin{3}; ok=true;
        for k=1:size(puntos,1)
            if ~libre(e,actual,puntos(k,:)), ok=false; break; end
            actual=puntos(k,:);
        end
        varargout{1}=ok;
    case 'geometria'
        varargout{1}=geometria(varargin{:});
    case 'validar_inicio'
        validarInicio(varargin{:});
    otherwise
        error('RRT_Reactivo:Accion','Accion desconocida: %s.',accion);
end
end

function e = cargar(archivo,parametros)
% Leer el .mat y convertir sus obstaculos al mismo UFRAME 3 del robot.
% Se admiten el formato tridimensional del ejemplo y el formato XY antiguo.
if nargin<2, parametros=Comunicacion('parametros'); end
if isfield(parametros,'planificador'), e.planificador=parametros.planificador; end
e.herramienta=geometria(0,0);
if isfield(parametros,'herramienta')
    g=parametros.herramienta;
    e.herramienta=geometria(g.diametro_mm,g.longitud_mm,g.eje_cuerpo_uf);
end
if ~isfile(archivo), error('RRT_Reactivo:Archivo','No existe: %s. Iniciar el emisor Python.',archivo); end
marca=dir(archivo);
e.archivo=fullfile(marca.folder,marca.name);
e.marcaArchivo=[marca.datenum,marca.bytes];
d = load(archivo);
e.mapaNativo=[]; e.inicioGrid=[]; e.metaGrid=[];
e.colOrigen=zeros(0,3); e.colTamano=zeros(0,3);
if isfield(d,'threeDimMap') && isfield(d,'workspaceSizeMM') && isfield(d,'voxelSizeMM')
    % Mapa 3D: cada voxel ocupado se representa como una caja para colision.
    e.limites=reshape(double(d.workspaceSizeMM),1,3);
    e.resolucion=campo(d,'voxelSizeMM',5);
    if any(~isfinite(d.threeDimMap(:))) || any(d.threeDimMap(:)~=0 & d.threeDimMap(:)~=1)
        error('RRT_Reactivo:Datos','threeDimMap debe contener solo 0 y 1.');
    end
    e.mapaNativo=logical(d.threeDimMap);
    dimensiones=[size(e.mapaNativo,1),size(e.mapaNativo,2),size(e.mapaNativo,3)];
    if ~isequal(dimensiones,ceil(e.limites/e.resolucion))
        error('RRT_Reactivo:Datos','Cuadricula y workspaceSizeMM incompatibles.');
    end
    e.inicio=round(reshape(double(d.start_mm),1,3));
    e.meta=round(reshape(double(d.goal_mm),1,3));
    e.inicioGrid=reshape(double(d.start_vertex),1,3);
    e.metaGrid=reshape(double(d.goal_vertex),1,3);
    extremos=[e.inicioGrid;e.metaGrid];
    if any(~isfinite(extremos(:))) || any(extremos(:)~=fix(extremos(:))) ...
            || any(any(extremos<1 | extremos>dimensiones))
        error('RRT_Reactivo:Datos','Extremos de la cuadricula invalidos.');
    end
    [e.colOrigen,e.colTamano]=cajasMapa(e.mapaNativo,e.resolucion);
    if isfield(d,'obstacles_mm') && ~isempty(d.obstacles_mm)
        cajas=reshape(double(d.obstacles_mm),[],6);
        e.origen=cajas(:,1:3); e.tamano=cajas(:,4:6)-e.origen;
    else
        e.origen=e.colOrigen; e.tamano=e.colTamano;
    end
    e.margen=0; % La ocupacion recibida ya incluye la discretizacion de la camara.
else
    % Compatibilidad con mapas anteriores definidos mediante rectangulos XY.
    campos = {'workspace_x_mm','workspace_y_mm','start_xy_mm','goal_xy_mm', ...
        'obstacleStartXY_mm','obstacleLengthXY_mm'};
    for j = 1:numel(campos)
        if ~isfield(d,campos{j}), error('RRT_Reactivo:Datos','Falta %s.',campos{j}); end
    end
    if numel(d.start_xy_mm)~=2 || numel(d.goal_xy_mm)~=2
        error('RRT_Reactivo:Datos','Inicio/meta XY deben tener dos coordenadas.');
    end
    e.limites = round([d.workspace_x_mm(1),d.workspace_y_mm(1),campo(d,'workspace_z_mm',200)]);
    e.inicio = round([reshape(d.start_xy_mm,1,2),campo(d,'start_z_mm',8)]);
    e.meta = round([reshape(d.goal_xy_mm,1,2),campo(d,'goal_z_mm',8)]);
    xy = round(d.obstacleStartXY_mm);
    lxy = round(d.obstacleLengthXY_mm);
    n = size(xy,1);
    if size(xy,2)~=2 || ~isequal(size(xy),size(lxy))
        error('RRT_Reactivo:Datos','Obstaculos deben ser matrices N x 2.');
    end
    if isfield(d,'obstacleHeight_mm'), alturas=round(d.obstacleHeight_mm(:)); else, alturas=15; end
    if isscalar(alturas), alturas=repmat(alturas,n,1); end
    if numel(alturas)~=n, error('RRT_Reactivo:Datos','Una altura por obstaculo.'); end
    e.origen = [xy,zeros(n,1)];
    e.tamano = [lxy,alturas];
    e.margen = campo(d,'collision_margin_mm',2);
    e.resolucion = campo(d,'map_resolution_mm',1);
end
% Prueba en ROBOGUIDE: conservar el mapa y sus obstaculos en UFRAME 3,
% pero bajar los dos destinos de la ruta. No se modifica el .mat original.
bajada=0;
if isfield(parametros,'planificador') && ...
        isfield(parametros.planificador.configuracion,'pruebaBajarRuta_mm')
    bajada=parametros.planificador.configuracion.pruebaBajarRuta_mm;
end
validateattributes(bajada,{'numeric'},{'scalar','integer','>=',0,'<=',140});
e.inicio(3)=e.inicio(3)-bajada;
e.meta(3)=e.meta(3)-bajada;
e.expansion = parametros.paso_mm;
% Verificar los datos antes de permitir que la ruta llegue a OMPLCONT.
if e.expansion<4 || e.expansion>100
    error('RRT_Reactivo:Datos','u debe estar entre 4 y 100 mm.');
end
if e.resolucion<1 || e.resolucion>10
    error('RRT_Reactivo:Datos','map_resolution_mm debe estar entre 1 y 10 mm.');
end
e.id = campo(d,'scenario_id',0);
e.version = campo(d,'scenario_version',0);
% Este valor corresponde al montaje previo: tablero en Z=0 de UFRAME 3 y
% garra extendida 130 mm bajo el TCP. La nueva celda debe usar un mapa
% medido en su propio UFRAME 3 antes de ejecutar movimientos.
% Z=150 deja 20 mm libres bajo esa hipotesis geometrica.
% El piso de viaje baja junto con los extremos; con 140 mm queda en 10 mm.
% La bajada final de la garra sigue siendo 30 mm desde cada extremo.
e.zMinTCP_mesa_mm = 140-bajada;
% En la prueba, los puntos nuevos del RRT se muestrean en la banda baja.
% Solo el acercamiento desde una pose inicial alta puede quedar por encima.
e.zTechoPrueba_mm=e.limites(3)-bajada;
valores = [e.limites,e.inicio,e.meta,e.origen(:).',e.tamano(:).',e.margen];
if any(~isfinite(valores)) || any(e.limites<[4,4,2]) || prod(ceil(e.limites/e.resolucion)+1)>2e7 ...
        || any(e.tamano(:)<1) || e.margen<0 ...
        || any(e.inicio<0 | e.inicio>e.limites) || any(e.meta<0 | e.meta>e.limites)
    error('RRT_Reactivo:Datos','Dimensiones, alturas o extremos invalidos.');
end
if any(any(e.origen(:,1:2)<0)) || any(any(e.origen+e.tamano>e.limites))
    error('RRT_Reactivo:Datos','Obstaculo fuera del espacio de trabajo.');
end
% Un mapa antiguo con extremos bajo la mesa no puede enviarse al robot.
if e.inicio(3)<e.zMinTCP_mesa_mm || e.meta(3)<e.zMinTCP_mesa_mm
    error('Mesa:ExtremosBajos', ...
        'Inicio y meta deben tener Z >= %.0f mm en UFRAME 3.',e.zMinTCP_mesa_mm);
end
e.firma = {e.limites,e.inicio,e.meta,e.origen,e.tamano,e.margen,e.resolucion, ...
    e.expansion,e.mapaNativo,e.inicioGrid,e.metaGrid,e.herramienta,e.zMinTCP_mesa_mm, ...
    e.zTechoPrueba_mm};
if isfield(e,'planificador'), e.firma{end+1}=e.planificador; end
end

function valor = campo(d,nombre,defecto)
% Leer un escalar opcional del archivo .mat o aplicar su valor por defecto.
if isfield(d,nombre)
    v = d.(nombre);
    if ~isscalar(v) || ~isfinite(v), error('RRT_Reactivo:Datos','%s debe ser escalar finito.',nombre); end
    valor=double(v);
else
    valor=defecto;
end
end

function [origen,tamano] = cajasMapa(mapa,resolucion)
% Agrupar voxeles ocupados contiguos como cajas XYZ para reducir consultas.
origen=zeros(0,3); tamano=zeros(0,3);
limites=[size(mapa,1),size(mapa,2),size(mapa,3)];
while any(mapa(:))
    [x,y,z]=ind2sub(limites,find(mapa,1));
    xx=x; yy=y; zz=z;
    while xx<limites(1) && mapa(xx+1,y,z), xx=xx+1; end
    while yy<limites(2) && all(mapa(x:xx,yy+1,z),'all'), yy=yy+1; end
    while zz<limites(3) && all(mapa(x:xx,y:yy,zz+1),'all'), zz=zz+1; end
    origen(end+1,:)=[x-1,y-1,z-1]*resolucion; %#ok<AGROW>
    tamano(end+1,:)=[xx-x+1,yy-y+1,zz-z+1]*resolucion; %#ok<AGROW>
    mapa(x:xx,y:yy,z:zz)=false;
end
end

function ok = libre(e,a,b)
% Revisar limites, altura sobre el tablero e interseccion con cada caja.
% La caja se expande por la geometria de la garra: asi se prueba el TCP.
ok=false;
tol=1e-3; % Ruido de POS[3] single en los limites, en mm.
if numel(a)~=3 || numel(b)~=3 || any(~isfinite([a,b])) ...
        || any(a<-tol | a>e.limites+tol) || any(b<-tol | b>e.limites+tol), return; end
% Cada segmento es lineal en XYZ; si un extremo baja, el tramo toca esa Z.
if a(3)<e.zMinTCP_mesa_mm-tol || b(3)<e.zMinTCP_mesa_mm-tol, return; end
v=b-a;
origen=e.origen; tamano=e.tamano;
if ~isempty(e.mapaNativo), origen=e.colOrigen; tamano=e.colTamano; end
for j=1:size(origen,1)
    minimo=origen(j,:)-e.herramienta.max_mm-e.margen;
    maximo=origen(j,:)+tamano(j,:)-e.herramienta.min_mm+e.margen;
    entrada=0; salida=1;
    for eje=1:3
        if abs(v(eje))<1e-12
            if a(eje)<minimo(eje) || a(eje)>maximo(eje)
                entrada=2; break;
            end
        else
            t=sort(([minimo(eje),maximo(eje)]-a(eje))/v(eje));
            entrada=max(entrada,t(1)); salida=min(salida,t(2));
            if entrada>salida, break; end
        end
    end
    if entrada<=salida, return; end
end
ok=true;
end


function dibujarPlan(e,ruta,detalle,fase)
% Mostrar mapa, ramas del RRT, ruta del TCP y punto inferior de la garra.
fig=figure(2); clf(fig); set(fig,'Color','w','Name',['RRT MATLAB | ' detalle.algorithm]);
ax=axes('Parent',fig,'Color','w','XColor','k','YColor','k','ZColor','k', ...
    'FontSize',11,'GridColor',[.65 .65 .65],'GridAlpha',.25); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,3);
caras=[1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8;1 2 3 4;5 6 7 8];
for k=1:size(e.origen,1)
    a=e.origen(k,:);d=e.tamano(k,:);
    v=a+[0 0 0;d(1) 0 0;d(1) d(2) 0;0 d(2) 0;0 0 d(3);d(1) 0 d(3);d;0 d(2) d(3)];
    patch(ax,'Vertices',v,'Faces',caras,'FaceColor',[.7 .7 .7],'HandleVisibility','off');
end
xyz=zeros(0,3);
if ~isempty(detalle.arbol), xyz=vertcat(detalle.arbol.vertex); end
enlaces=detalle.conexiones; ramas=nan(3*size(enlaces,1),3);
for k=1:size(enlaces,1), ramas(3*k-2:3*k-1,:)=xyz(enlaces(k,:),:); end
hr=plot3(ax,ramas(:,1),ramas(:,2),ramas(:,3),'b-');
hn=plot3(ax,xyz(:,1),xyz(:,2),xyz(:,3),'g.');
color='r'; if fase==2, color=[.6 .3 .1]; end
hp=plot3(ax,ruta(:,1),ruta(:,2),ruta(:,3),'.-','Color',color,'LineWidth',2);
graficos=[hr hn hp]; etiquetas={'Aristas RRT','Nodos RRT','Ruta del TCP'};
% Dibujar tambien la parte inferior de la garra: el TCP esta sobre ella.
% Asi se ve por que la caja en Z=0..122 obliga a rodearla.
if e.herramienta.longitud_mm>0
    zInferior=ruta(:,3)+e.herramienta.min_mm(3);
    hg=plot3(ax,ruta(:,1),ruta(:,2),zInferior,'m--','LineWidth',1.5);
    graficos=[graficos hg]; etiquetas{end+1}='Extremo inferior de la garra';
end
legend(ax,graficos,etiquetas,'Location','best', ...
    'Color','w','TextColor','k','EdgeColor',[.25 .25 .25]);
xlim(ax,[0 e.limites(1)]);ylim(ax,[0 e.limites(2)]);zlim(ax,[0 e.limites(3)]);
xlabel(ax,'X (mm)','Color','k');ylabel(ax,'Y (mm)','Color','k');zlabel(ax,'Z (mm)','Color','k');
title(ax,{['RRT MATLAB | ' detalle.algorithm],sprintf('%.4f s',detalle.segundos)},'Interpreter','none','Color','k');
drawnow limitrate;
end

function g = geometria(diametro_mm,longitud_mm,eje_cuerpo_uf)
% Envolvente de la garra, desde el TCP hacia abajo, en UFRAME 3.
if nargin<1, diametro_mm=35; end
if nargin<2, longitud_mm=130; end % Incluye el cuerpo que el modelo anterior omitio.
if nargin<3, eje_cuerpo_uf=[0 0 -1]; end % W180 P0 R-90 apunta la garra hacia la mesa.
validateattributes(diametro_mm,{'numeric'},{'real','scalar','finite','nonnegative'});
validateattributes(longitud_mm,{'numeric'},{'real','scalar','finite','nonnegative'});
validateattributes(eje_cuerpo_uf,{'numeric'},{'real','finite','size',[1 3]});
if norm(eje_cuerpo_uf)<1e-12
    error('geometria:Eje','El eje del cuerpo no puede ser nulo.');
end
u=double(eje_cuerpo_uf)/norm(eje_cuerpo_uf);
r=double(diametro_mm)/2;
radial=r*sqrt(max(0,1-u.^2));
minimo=min(0,longitud_mm*u)-radial;
maximo=max(0,longitud_mm*u)+radial;
modelo='cilindro_envolvente';
if longitud_mm==0, modelo='huella'; end
if diametro_mm==0 && longitud_mm==0, modelo='punto'; end
g=struct('diametro_mm',double(diametro_mm),'radio_mm',r, ...
    'longitud_mm',double(longitud_mm),'eje_cuerpo_uf',u, ...
    'min_mm',minimo,'max_mm',maximo,'modelo',modelo);
end

function validarInicio(e,actual)
% Explicar por que el TCP medido no permite iniciar el acercamiento.
if RRT_Reactivo('libre',e,actual,actual), return; end
tol=1e-3; % Misma tolerancia numerica de POS[3] que usa 'libre'.
if any(actual<-tol | actual>e.limites+tol)
    error('main:InicioActual', ...
        ['TCP actual [%.3f %.3f %.3f] mm fuera del mapa: ', ...
         'limites X=[0 %.3f], Y=[0 %.3f], Z=[0 %.3f] mm. ', ...
         'Para arrancar desde Home, el mapa debe incluir y validar el trayecto ', ...
         'hasta el inicio [%.3f %.3f %.3f] mm. No se autoriza movimiento.'], ...
        actual(1),actual(2),actual(3),e.limites(1),e.limites(2),e.limites(3), ...
        e.inicio(1),e.inicio(2),e.inicio(3));
end
error('main:InicioActual', ...
    ['TCP actual [%.3f %.3f %.3f] mm dentro de un obstaculo o del margen ', ...
     'de la garra. Revisar el mapa y la posicion antes de iniciar ', ...
     'el acercamiento a [%.3f %.3f %.3f] mm. No se autoriza movimiento.'], ...
    actual(1),actual(2),actual(3),e.inicio(1),e.inicio(2),e.inicio(3));
end
