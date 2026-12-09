function C = br_candidatos(cfg, n, seed)
%BR_CANDIDATOS Ganancias cercanas a la teoria y modos discretos de filtro.
%   Orden K = [KD_P KD_I KQ_P KQ_I KV_P KV_I].
%   Los limites multiplicativos son restricciones, no solo penalizaciones.
%   Incluye un candidato teorico EXACTO por cada filtro y completa hasta n.
%   Los filtros son decisiones de diseno; no se mezclan con incertidumbres.
%   cfg.gains.active permite fijar ganancias (incluidas ganancias cero).

if nargin < 3, seed = 1; end
validateattributes(n, {'numeric'}, {'scalar','integer','positive','finite'});
K0 = reshape(cfg.gains.theory, 1, []);
if numel(K0) ~= 6 || any(~isfinite(K0)) || any(K0 < 0)
    error('BR:Candidates:Theory', 'Rellene seis ganancias teoricas finitas no negativas.');
end
if isfield(cfg.gains,'active') && ~isempty(cfg.gains.active)
    mask = reshape(cfg.gains.active,1,[]);
    if numel(mask) ~= 6 || any(~ismember(mask,[0 1]))
        error('BR:Candidates:Active', 'gains.active debe contener seis valores logicos.');
    end
    mask = logical(mask);
else
    mask = true(1,6);
end
if any(K0(mask) <= 0)
    error('BR:Candidates:Zero', 'Una ganancia activa debe ser positiva; fije los ceros como inactivos.');
end
lo = localExpand(cfg.gains.lower_factor);
hi = localExpand(cfg.gains.upper_factor);
if any(~isfinite([lo hi])) || any(lo <= 0) || any(hi < lo) || ...
        any(lo(mask) > 1) || any(hi(mask) < 1)
    error('BR:Candidates:Bounds', 'Factores positivos, ordenados y que contengan 1 en ganancias activas.');
end
lo(~mask) = 1; hi(~mask) = 1;
modes = 0:3;
if isfield(cfg,'filters') && isfield(cfg.filters,'modes')
    modes = reshape(cfg.filters.modes,1,[]);
end
if isempty(modes) || ~isnumeric(modes) || any(~isfinite(modes)) || ...
        any(modes < 0) || any(modes ~= floor(modes)) || numel(unique(modes)) ~= numel(modes)
    error('BR:Candidates:Filters', 'filters.modes debe ser una lista no vacia de enteros unicos >= 0.');
end
nf = numel(modes);
if n < nf
    error('BR:Candidates:Budget', 'n debe ser al menos %d: una referencia teorica por filtro.',nf);
end
proto = struct('id','','K',zeros(1,6),'factors',ones(1,6), ...
    'filter_id',0,'origin','');
C = repmat(proto,n,1);
% Cada fila de LHS ocupa un estrato en cada ganancia activa: no se genera
% una malla cartesiana de todas las combinaciones posibles.
U = br_muestrear(n-nf, sum(mask), 'lhs', seed);
for i = 1:n
    factors = ones(1,6);
    if i <= nf
        origin = 'theory';
        mode = modes(i);
    else
        factors(mask) = exp(log(lo(mask)) + U(i-nf,:).*(log(hi(mask))-log(lo(mask))));
        origin = 'lhs_log_factors';
        mode = modes(1+mod(i-nf-1,nf));
    end
    C(i).id = sprintf('K_%04d',i);
    C(i).K = K0.*factors;
    C(i).factors = factors;
    C(i).filter_id = mode;
    C(i).origin = origin;
end
end

function v = localExpand(v)
v = reshape(v,1,[]);
if isscalar(v), v = repmat(v,1,6); end
if numel(v) ~= 6
    error('BR:Candidates:FactorShape','Cada factor debe ser escalar o de longitud seis.');
end
end
