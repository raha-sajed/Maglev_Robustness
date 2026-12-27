function dx = maglev_ode(t, x, u, params, varargin)
    % maglev_ode: Nonlinear dynamics of the Quanser Maglev system
    %
    % Supports both 2nd-order (mechanical only) and 3rd-order (electromechanical):
    %   - If length(x) == 2: x = [pos; vel], u = coil current I (A)
    %   - If length(x) == 3: x = [pos; vel; current], u = coil voltage V (V)

    m = params.m;
    k = params.k;
    g = params.g;

    % Prevent division by zero if ball hits the electromagnet (x <= 0)
    pos = max(x(1), 1e-5);
    vel = x(2);

    if length(x) == 2
        % --- 2nd-Order Mechanical Model ---
        I = u;
        dx1 = vel;
        dx2 = g - (k / (2 * m)) * (I^2 / pos^2);
        dx  = [dx1; dx2];
    else
        % --- 3rd-Order Electromechanical Model ---
        L  = params.L;
        R  = params.R;
        Rs = params.Rs;
        
        I = x(3);
        V = u;
        
        use_nonlinear_L = true;
        if ~isempty(varargin)
            use_nonlinear_L = varargin{1};
        end
        
        % Mechanical dynamics
        dx1 = vel;
        dx2 = g - (k / (2 * m)) * (I^2 / pos^2);
        
        % Electrical dynamics (RL circuit)
        if use_nonlinear_L
            L_eff = L + k / pos;
            dx3 = (-(R + Rs) * I + k * (vel / pos^2) * I + V) / L_eff;
        else
            dx3 = -((R + Rs) / L) * I + (1 / L) * V;
        end
        
        dx = [dx1; dx2; dx3];
    end
end