%% AeroVerify MATLAB Reference Model
% DO-178C-inspired verification demonstration.
% This is NOT certification evidence.

clear;
clc;
close all;

%% Controller Configuration
dt = 0.02;

kp = 0.08;
ki = 0.12;
kd = 0.002;

integrator_limit = 5.0;
output_min = -1.0;
output_max = 1.0;

altitude_min = 0.0;
altitude_max = 1000.0;

stale_timeout_ms = 100;
stuck_count_limit = 10;
degraded_limit = 5;

fprintf('AeroVerify MATLAB Reference Model\n');
fprintf('--------------------------------\n');
fprintf('Sample time: %.3f seconds\n', dt);
fprintf('Kp: %.3f\n', kp);
fprintf('Ki: %.3f\n', ki);
fprintf('Kd: %.3f\n', kd);
fprintf('Integrator limit: %.2f\n', integrator_limit);
fprintf('Output limits: %.2f to %.2f\n', ...
    output_min, output_max);
fprintf('Configuration loaded successfully.\n');

%% Build configuration structure
cfg.dt = dt;
cfg.kp = kp;
cfg.ki = ki;
cfg.kd = kd;
cfg.integrator_limit = integrator_limit;
cfg.output_min = output_min;
cfg.output_max = output_max;

%% Generate scenarios
N = 500;
k = (0:N-1)';
t = k*dt;
t_ms = k*20;

% Scenario 1: Step
sp1 = 100*(t >= 1);
alt1 = 100*(1-exp(-max(t-1,0)/2)) + 0.001*k;

% Scenario 2: Ramp
sp2 = min(20*t,150);
alt2 = max(sp2-8,0) + 0.001*k;

% Scenario 3: Noisy altitude hold
rng(42);
sp3 = 100*ones(N,1);
alt3 = 100 + 0.8*randn(N,1) + 0.001*k;

%% Scenario safety checks
scenarios = {alt1, alt2, alt3};

for i = 1:3
    a = scenarios{i};

    assert(all(a >= altitude_min & a <= altitude_max), ...
        'Scenario %d altitude out of range.', i);

    assert(all(diff(a) ~= 0), ...
        'Scenario %d contains identical consecutive readings.', i);
end

%% Run reference model
out1 = run_scenario(sp1, alt1, cfg);
out2 = run_scenario(sp2, alt2, cfg);
out3 = run_scenario(sp3, alt3, cfg);

%% Export test vectors
export_vectors('step', t_ms, sp1, alt1, out1);
export_vectors('ramp', t_ms, sp2, alt2, out2);
export_vectors('noisy', t_ms, sp3, alt3, out3);

%% Plot results
figure;

subplot(3,1,1);
plot(t, out1);
title('Step: Controller Output');
ylabel('Output');
grid on;

subplot(3,1,2);
plot(t, out2);
title('Ramp: Controller Output');
ylabel('Output');
grid on;

subplot(3,1,3);
plot(t, out3);
title('Noisy Hold: Controller Output');
ylabel('Output');
xlabel('Time (s)');
grid on;

fprintf('\nExported 3 vector files.\n');

%% ================= LOCAL FUNCTIONS =================
% ALL LOCAL FUNCTIONS MUST REMAIN BELOW SCRIPT CODE.

function out = run_scenario(sp, alt, cfg)

    st.integ = 0;
    st.prev_err = 0;

    out = zeros(size(sp));

    for n = 1:numel(sp)
        [out(n), st] = althold_ref(sp(n), alt(n), st, cfg);
    end
end

function [out, st] = althold_ref(sp, alt, st, cfg)

    err = sp - alt;

    % Derivative on error.
    % C initializes prev_error to zero.
    d = (err - st.prev_err) / cfg.dt;
    st.prev_err = err;

    % Candidate integrator update
    old_integrator = st.integ;

    cand = old_integrator + err*cfg.dt;

    cand = min(max(cand, -cfg.integrator_limit), ...
        cfg.integrator_limit);

    % PID terms
    p = cfg.kp*err;
    iterm = cfg.ki*cand;
    dterm = cfg.kd*d;

    unsat = p + iterm + dterm;

    sat = min(max(unsat, cfg.output_min), ...
        cfg.output_max);

    % Conditional integration / anti-windup
    if (unsat > cfg.output_max && err > 0) || ...
       (unsat < cfg.output_min && err < 0)

        integ = old_integrator;
    else
        integ = cand;
    end

    % Match the C implementation:
    % rollback the integrator state when anti-windup triggers,
    % but clamp the output calculated using the candidate integrator.
    out = sat;

    st.integ = integ;
end

function export_vectors(name, t_ms, sp, alt, out)

    filename = ['vectors_' name '.csv'];

    fid = fopen(filename, 'w');

    if fid == -1
        error('Could not create file: %s', filename);
    end

    fprintf(fid, ...
        'timestamp_ms,setpoint,altitude,expected_output\n');

    for n = 1:numel(sp)
        fprintf(fid, '%d,%.9g,%.9g,%.9g\n', ...
            t_ms(n), sp(n), alt(n), out(n));
    end

    fclose(fid);
end