function varargout=Comunicacion(varargin)
% COMUNICACION Punto de entrada del ejemplo con RRT sencillo en MATLAB.
%   Comunicacion('planificar') calcula y dibuja una ruta, sin mover el robot.
%   Comunicacion('diagnostico') comprueba la conexion y los registros SNPX.
%   Comunicacion('probar') ejecuta un ciclo de ida y vuelta con OMPLCONT.
%   Comunicacion() repite los ciclos hasta detenerlo desde MATLAB.
%   El mapa entorno_realtime.mat debe pertenecer al UFRAME 3 de la celda
%   abierta en ROBOGUIDE. Las coordenadas de G14 no sirven en otra celda.
%   El TP OMPLCONT debe estar ejecutandose antes de 'probar' o del modo normal.
%   Tambien se admite Comunicacion('planificar',rutaDelMapa).
carpeta=fileparts(mfilename('fullpath'));
% Usar siempre los .m de esta misma carpeta, aunque haya otras copias abiertas.
addpath(carpeta,'-begin');
cfg=Configuracion();
% Una configuracion externa es opcional; por defecto se usa Configuracion.m.
if ~isempty(varargin) && isstruct(varargin{1})
    cfg=varargin{1}; varargin(1)=[];
end
if ~strcmp(cfg.algoritmo,'RRT'), error('RRT:Algoritmo','Esta copia usa RRT simple.'); end
if ~strcmp(cfg.terminacion,'FINE'), error('RRT:Terminacion','RoboGuide requiere FINE.'); end
p=struct('carpetaAlgoritmo',carpeta,'paso_mm',cfg.paso_mm,'red',cfg.red);
p.movimiento=struct('bloqueMax',4,'descenso_mm',cfg.descenso_mm, ...
    'holgura_cnt_mm',cfg.holgura_cnt_mm,'maxPuntosContinuos',50);
% En esta prueba el TCP se toma en la punta: la garra no sobresale hacia
% abajo del TCP. El radio lateral sigue siendo 17.5 mm.
if isfield(cfg,'pruebaBajarRuta_mm') && cfg.pruebaBajarRuta_mm>0
    p.herramienta=RRT_Reactivo('geometria',35,0);
else
    p.herramienta=RRT_Reactivo('geometria');
end
p.comunicacion=struct('direccionPosicion',10001);
p.planificador=struct('nombre',cfg.algoritmo,'etiqueta','RRT simple', ...
    'configuracion',cfg);
% Entregar parametros sin abrir la conexion sirve para funciones auxiliares.
if ~isempty(varargin) && strcmpi(varargin{1},'parametros')
    varargout{1}=p; return;
end
if ~isempty(varargin) && strcmpi(varargin{1},'planificar')
    archivo=fullfile(carpeta,'entorno_realtime.mat');
    if numel(varargin)>1, archivo=varargin{2}; end
    e=RRT_Reactivo('cargar',archivo,p);
    [ruta,detalle]=RRT_Reactivo('planificar',e,e.inicio,e.meta,1,true);
    varargout={ruta,detalle}; return;
end
% 'probar' usa exactamente el mismo protocolo continuo que el modo normal,
% pero se detiene despues de una sola ida y vuelta. El tercer argumento de
% RoboGuide es un hueco reservado por su interfaz original.
if ~isempty(varargin) && strcmpi(varargin{1},'probar')
    RoboGuide(p,'continuo',[],[],[],[],1);
    return;
end
% Se conserva la interfaz original para diagnostico, continuo y realtime.
RoboGuide(p,varargin{:});
end
