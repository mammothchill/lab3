function gst = urFwdKin(q, type)
% compute fk of ur5e using product of epxonentials
%
% inputs:
%   q: 6x1 vector of input angles (theta1, ..., theta6)
%   type: 'ur5' or 'ur5e' (in case we need to change it for wtv reason)
%
% output:
%   gst: SE(3) matrix from base_link to tool0


    % define link lengths
    if strcmpi(type, 'ur5')
        L0 = 0.0892;
        L1 = 0.425;
        L2 = 0.392;
        L3 = 0.1093;
        L4 = 0.09475;
        L5 = 0.0825;
    elseif strcmpi(type, 'ur5e')
        L0 = 0.1625;
        L1 = 0.425;
        L2 = 0.392;
        L3 = 0.1333;
        L4 = 0.0997;
        L5 = 0.0996;
    else
        error('invalid robot type');
    end

    % gst(0)
    R0 = [-1,  0, 0;
           0,  0, 1;
           0, -1, 0];
    p0 = [0; L3 + L5; L0 + L1 + L2 + L4];
    gst0 = [R0, p0; 0, 0, 0, 1];
    
    
    % axes of rotation and pts on each axis
    w1 = [0; 0; 1];   p1 = [0; 0; 0];
    w2 = [0; 1; 0];   p2 = [0; 0; L0];
    w3 = [0; 1; 0];   p3 = [0; 0; L0 + L1];
    w4 = [0; 1; 0];   p4 = [0; 0; L0 + L1 + L2];
    w5 = [0; 0; -1];  p5 = [0; L3; L0 + L1 + L2];
    w6 = [0; 1; 0];   p6 = [0; L3 + L5; L0 + L1 + L2 + L4];

    % unscaled twists xi_i = [w_i; v_i] with v_i = -w_i x p_i
    xi1 = [w1; -cross(w1, p1)];
    xi2 = [w2; -cross(w2, p2)];
    xi3 = [w3; -cross(w3, p3)];
    xi4 = [w4; -cross(w4, p4)];
    xi5 = [w5; -cross(w5, p5)];
    xi6 = [w6; -cross(w6, p6)];

    % PoE: g_st(q) = exp(xi1*q1)*...*exp(xi6*q6)*gst0
    gst = EXPCF(xi1 * q(1)) * ...
          EXPCF(xi2 * q(2)) * ...
          EXPCF(xi3 * q(3)) * ...
          EXPCF(xi4 * q(4)) * ...
          EXPCF(xi5 * q(5)) * ...
          EXPCF(xi6 * q(6)) * gst0;
end