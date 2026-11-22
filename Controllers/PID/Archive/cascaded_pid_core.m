function out_vec = cascaded_pid_core(u)
%CASCADED_PID_CORE Evaluates cascaded PID+PI and 3rd-order nonlinear Maglev dynamics.
    params      = evalin('base', 'params');
    Kp          = evalin('base', 'Kp');
    Ki          = evalin('base', 'Ki');
    Kd          = evalin('base', 'Kd');
    N_pid       = evalin('base', 'N_pid');
    Kb          = evalin('base', 'Kb');
    kpe         = evalin('base', 'kpe');
    kie         = evalin('base', 'kie');
    Kbi         = evalin('base', 'Kbi');
    current_min = evalin('base', 'current_min');
    current_max = evalin('base', 'current_max');
    voltage_min = evalin('base', 'voltage_min');
    voltage_max = evalin('base', 'voltage_max');

    x       = u(1);
    v       = u(2);
    i_coil  = u(3);
    x_df    = u(4);
    int_pid = u(5);
    int_pi  = u(6);

    % 1. Outer-Loop Position PIDF Controller
    e_pos = params.x0 - x;
    d_df  = N_pid * (e_pos - x_df);
    u_p   = Kp * e_pos;
    u_d   = Kd * d_df;

    ir_unsat  = params.i0 + u_p + int_pid + u_d;
    ir_sat    = min(max(ir_unsat, current_min), current_max);
    d_int_pid = Ki * e_pos + Kb * (ir_sat - ir_unsat);

    % 2. Inner-Loop Current PI Controller
    e_cur    = ir_sat - i_coil;
    v_unsat  = params.v0 + kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, voltage_min), voltage_max);
    d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

    % 3. Nonlinear Electromechanical Plant (with variable inductance L(x))
    pos = max(x, 1e-5);
    dx  = v;
    dv  = params.g - (params.k / (2 * params.m)) * (i_coil^2 / pos^2);
    di  = -((params.R + params.Rs) / params.L) * i_coil + ...
          (params.k / params.L) * (v / pos^2) * i_coil + (1 / params.L) * v_sat;

    out_vec = [dx; dv; di; d_df; d_int_pid; d_int_pi; ir_sat; v_sat; e_pos];
end