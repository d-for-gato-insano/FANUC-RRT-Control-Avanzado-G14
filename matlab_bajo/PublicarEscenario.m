function destino=PublicarEscenario(origen)
% Copiar un mapa predefinido o propio al archivo observado por MATLAB.
carpeta=fileparts(mfilename('fullpath'));
if nargin<1, origen='escenario_actual (2).mat'; end
if ~isfile(origen), origen=fullfile(carpeta,'mapas_variantes',char(origen)); end
if ~isfile(origen), error('Escenario:Archivo','No existe %s.',origen); end
d=load(origen);
if isfield(d,'scenario_version'), v=double(d.scenario_version)+1; else, v=1; end
destino=fullfile(carpeta,'entorno_realtime.mat');
if isfile(destino)
    anterior=load(destino,'scenario_version');
    if isfield(anterior,'scenario_version'), v=max(v,double(anterior.scenario_version)+1); end
end
d.scenario_version=v;
temporal=[tempname(carpeta) '.mat'];
save(temporal,'-struct','d');
[ok,mensaje]=movefile(temporal,destino,'f');
if ~ok, if isfile(temporal), delete(temporal); end; error('Escenario:Publicar','%s',mensaje); end
fprintf('Publicado: %s (version %d)\n',destino,v);
end
