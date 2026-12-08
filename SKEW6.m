function xi_hat = SKEW6(xi)
    w = xi(1:3);
    v = xi(4:6);
    w_hat = SKEW3(w);
    xi_hat = [w_hat v;
         0 0 0 0];
end