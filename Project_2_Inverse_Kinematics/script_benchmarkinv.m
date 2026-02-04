T = randT;

profile off
profile on

tic
for(ii = 1:1e6)
    T = inv(T);
end
toc

tic
for(ii = 1:1e6)
    T = invertT(T);
end
toc

profile report
profile off