function archivo = GenerarEscenario(nombre,numeroObjetos,tamanos,casillas)
% Crear cajas en una cuadricula 3x3 del plano XY; Z empieza en el suelo.
% Ejemplo: GenerarEscenario('mi_mapa',2,[30 20 50;20 20 35],[1 2;3 2]);
% casillas: 1=izquierda/abajo, 2=centro, 3=derecha/arriba.
carpeta=fileparts(mfilename('fullpath'));
base=load(fullfile(carpeta,'mapas_variantes','escenario_actual (2).mat'));
lim=reshape(double(base.workspaceSizeMM),1,3);
inicio=reshape(double(base.start_mm),1,3);
meta=reshape(double(base.goal_mm),1,3);
validateattributes(numeroObjetos,{'numeric'},{'scalar','integer','>=',0,'<=',9});
if numeroObjetos==0
    tamanos=zeros(0,3); casillas=zeros(0,2);
end
if isequal(size(tamanos),[1 3]) && numeroObjetos>1
    tamanos=repmat(tamanos,numeroObjetos,1);
end
validateattributes(tamanos,{'numeric'},{'real','finite','size',[numeroObjetos,3]});
validateattributes(casillas,{'numeric'},{'integer','>=',1,'<=',3,'size',[numeroObjetos,2]});
if any(tamanos(:)<=0), error('Escenario:Tamano','Cada tamano debe ser positivo.'); end
if size(unique(casillas,'rows'),1)~=numeroObjetos
    error('Escenario:Casilla','Use una casilla distinta para cada objeto.');
end
% Centro de cada una de las tres franjas por eje.
centros=[(2*casillas(:,1)-1).*lim(1)/6, ...
         (2*casillas(:,2)-1).*lim(2)/6];
origen=[centros-tamanos(:,1:2)/2,zeros(numeroObjetos,1)];
if any(tamanos(:,1)>lim(1)/3) || any(tamanos(:,2)>lim(2)/3) ...
        || any(tamanos(:,3)>lim(3))
    error('Escenario:Tamano','Caja fuera de su casilla o por encima del mapa.');
end
% El lector existente acepta esta representacion compacta sin voxelizar.
workspace_x_mm=lim(1); workspace_y_mm=lim(2); workspace_z_mm=lim(3);
start_xy_mm=inicio(1:2); goal_xy_mm=meta(1:2);
start_z_mm=inicio(3); goal_z_mm=meta(3);
obstacleStartXY_mm=origen(:,1:2);
obstacleLengthXY_mm=tamanos(:,1:2);
obstacleHeight_mm=tamanos(:,3);
collision_margin_mm=2; map_resolution_mm=5;
scenario_id=100; scenario_version=1;
if ~(ischar(nombre) || (isstring(nombre) && isscalar(nombre)))
    error('Escenario:Nombre','Indique un nombre de archivo.');
end
nombre=char(nombre);
if isempty(regexp(nombre,'^[a-zA-Z0-9_-]+$','once'))
    error('Escenario:Nombre','Nombre: solo letras, numeros, _ y -.');
end
archivo=fullfile(carpeta,'mapas_variantes',[nombre '.mat']);
if isfile(archivo), error('Escenario:Existe','Ya existe: %s',archivo); end
save(archivo,'workspace_x_mm','workspace_y_mm','workspace_z_mm', ...
    'start_xy_mm','goal_xy_mm','start_z_mm','goal_z_mm', ...
    'obstacleStartXY_mm','obstacleLengthXY_mm','obstacleHeight_mm', ...
    'collision_margin_mm','map_resolution_mm','scenario_id','scenario_version');
try
    e=RRT_Reactivo('cargar',archivo,Comunicacion('parametros'));
    if ~RRT_Reactivo('libre',e,e.inicio,e.inicio) || ...
            ~RRT_Reactivo('libre',e,e.meta,e.meta)
        error('Escenario:Extremos','Una caja tapa el inicio o la meta.');
    end
catch problema
    delete(archivo); rethrow(problema);
end
fprintf('Escenario guardado: %s\n',archivo);
end
