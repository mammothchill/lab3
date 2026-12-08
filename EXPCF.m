function T = EXPCF(xi)
    % extract angular and linear velocity
    w = xi(1:3);
    v = xi(4:6);
    theta = norm(w);
    
    % call SKEW6 to satisfy prompt, then safely extract the 3x3 skew block
    xi_hat = SKEW6(xi);
    w_hat = xi_hat(1:3, 1:3); 
    
    if theta < 1e-6
        % pure translation corner case
        T = [eye(3), v;
            0, 0, 0, 1];
    else
        % 1. guaranteed pure SO(3) rotation matrix block
        R = eye(3) + (sin(theta)/theta)*w_hat + ((1 - cos(theta))/theta^2)*(w_hat * w_hat);
        
        % 2. translation matrix block (V)
        V = eye(3) + ((1 - cos(theta))/theta^2)*w_hat + ((theta - sin(theta))/theta^3)*(w_hat * w_hat);
        p = V * v;
        
        % 3. assemble the final rigid-body transformation safely
        T = [R, p; 
             0, 0, 0, 1];
    end
end
