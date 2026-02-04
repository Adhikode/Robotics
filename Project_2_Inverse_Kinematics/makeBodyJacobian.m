function Jb = makeBodyJacobian(B_list, thetas)
    Jb = zeros(6, 0);
    Jb(:, length(thetas)) = B_list(:, length(thetas));
    T = eye(4);

    for ii = length(thetas)- 1: -1: 1
        T = T * twist2T(-B_list(:, ii+1), thetas(ii+1));
        Jb(:,ii) = makeAdjoint(T) * B_list(:, ii);
    end
end