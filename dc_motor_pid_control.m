clc; clear; close all;
bdclose('all');

model = 'DC_Motor_PID_Control';
if exist([model '.slx'], 'file')
    delete([model '.slx']);
end
new_system(model);
open_system(model);
set_param(model, 'Location', [100 100 950 600]);

J = 0.01;
b = 0.1;
K = 0.01;
R = 1;
L = 0.5;

num = K;
den = [J*L, (J*R + L*b), (b*R + K^2)];

add_block('simulink/Sources/Step', [model '/Desired Speed'], ...
    'Time', '0', 'Before', '0', 'After', '100', 'Position', [40 95 80 125]);
add_block('simulink/Math Operations/Sum', [model '/Sum'], ...
    'Inputs', '+-', 'Position', [140 95 170 125]);
add_block('simulink/Continuous/PID Controller', [model '/PID Controller'], ...
    'P', '18', 'I', '30', 'D', '1.5', 'Position', [220 90 280 130]);
add_block('simulink/Continuous/Transfer Fcn', [model '/DC Motor'], ...
    'Numerator', mat2str(num), 'Denominator', mat2str(den), 'Position', [340 90 420 130]);
add_block('simulink/Sinks/Scope', [model '/Scope'], ...
    'Position', [500 95 540 125]);
add_block('simulink/Sinks/To Workspace', [model '/To Workspace'], ...
    'VariableName', 'speed_data', 'Position', [500 165 570 195]);

add_line(model, 'Desired Speed/1', 'Sum/1');
add_line(model, 'Sum/1',           'PID Controller/1');
add_line(model, 'PID Controller/1','DC Motor/1');
add_line(model, 'DC Motor/1',      'Scope/1');
add_line(model, 'DC Motor/1',      'To Workspace/1', 'autorouting', 'on');
add_line(model, 'DC Motor/1',      'Sum/2',          'autorouting', 'on');

set_param(model, 'StopTime', '5');
set_param(model, 'Solver', 'ode45');
save_system(model);

out = sim(model);
open_system([model '/Scope']);
open_system(model);

ts = out.get('speed_data');
figure('Name', 'DC Motor PID Response', 'Color', 'w');
plot(ts.Time, ts.Data, 'b', 'LineWidth', 2); hold on;
yline(100, '--r', 'Desired Speed (100 rad/sec)', 'LineWidth', 1.5);
title('DC Motor Speed Response with PID Controller');
xlabel('Time (sec)');
ylabel('Speed (rad/sec)');
legend('Actual Motor Speed', 'Desired Speed', 'Location', 'southeast');
grid on;
