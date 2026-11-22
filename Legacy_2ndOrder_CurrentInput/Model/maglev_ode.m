function dx = maglev_ode(t, x, i, params)
    % maglev_ode: Nonlinear dynamics of a magnetic levitation system
    %
    % Inputs:
    %   t      - time (scalar, required by ode45 but not used explicitly)
    %   x      - state vector [position (m); velocity (m/s)]
    %   i      - input current (A)
    %   params - structure with fields: m, k, g
    %
    % Output:
    %   dx     - state derivatives [velocity; acceleration]
    %
    % Nonlinear ODE:
    %   dx1 = x2
    %   dx2 = g - (k/m) * (i^2 / x1^2)

    % Extract parameters
    m = params.m;
    k = params.k;
    g = params.g;

    % State derivatives
    dx1 = x(2);                              % velocity
    dx2 = g - (k / m) * (i^2 / x(1)^2);      % acceleration

    % Return column vector
    dx = [dx1; dx2];
end