function U = br_muestrear(n, d, method, seed)
%BR_MUESTREAR Puntos reproducibles en [0,1]^d, sin Statistics Toolbox.
%   U = br_muestrear(n,d,'lhs',seed) usa una muestra por estrato marginal.
%   U = br_muestrear(n,d,'iid',seed) usa uniformes independientes.
%   LHS NO son muestras IID y no sirven para el intervalo binomial de fallo.
%   Restaura el generador global al salir, incluso si ocurre un error.

if nargin < 4, seed = 1; end
validateattributes(n, {'numeric'}, {'real','scalar','finite','integer','nonnegative'});
validateattributes(d, {'numeric'}, {'real','scalar','finite','integer','nonnegative'});
validateattributes(seed, {'numeric'}, {'real','scalar','finite','integer','nonnegative','<=',2^32-1});
method = lower(char(method));
if ~ismember(method, {'lhs','iid'})
    error('BR:Sampling:Method', 'Metodo %s no disponible. Use lhs o iid.', method);
end
oldState = rng;
cleanup = onCleanup(@() rng(oldState)); %#ok<NASGU>
rng(double(seed), 'twister');
U = zeros(n,d);
if n == 0 || d == 0, return; end
switch method
    case 'iid'
        U = rand(n,d);
    case 'lhs'
        for j = 1:d
            U(:,j) = (randperm(n).' - 1 + rand(n,1))/n;
        end
end
end
