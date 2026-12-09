function b=br_binomial(failures,n,confidence)
%BR_BINOMIAL Cota superior exacta unilateral Clopper-Pearson.
% SOLO para ensayos IID independientes sobre un candidato congelado y una
% distribucion fijada ANTES de mirar las observaciones; no LHS/corners.
assert(isscalar(n)&&n>=0&&n==fix(n),'n invalido');
assert(isscalar(failures)&&failures>=0&&failures<=n&&failures==fix(failures),'fallos invalidos');
assert(isscalar(confidence)&&confidence>0&&confidence<1,'confianza invalida');
b=struct('n',n,'failures',failures,'confidence',confidence,'rate',NaN,'upper',NaN);
if n==0,return,end
b.rate=failures/n;
if failures==n
    b.upper=1;
elseif failures==0
    b.upper=-expm1(log(1-confidence)/n);
else
    b.upper=betaincinv(confidence,failures+1,n-failures);
end
end
