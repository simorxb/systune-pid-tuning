clear; % Clear the workspace

%% Plant

% Create 's' for transfer function representation
s = tf('s');

% Define the system transfer function (double integrator)
G = 1/s^2;

%% Controller

% Define a tunable PID with filtered derivative term:
%   C(s) = Kp + Ki/s + Kd*s/(Tf*s + 1)
C0 = tunablePID('C','pid');

% Constrain the tunable parameters
C0.Kp.Minimum = 0;    % Proportional gain non-negative
C0.Ki.Minimum = 0;    % Integral gain non-negative
C0.Kd.Minimum = 0;    % Derivative gain non-negative
C0.Tf.Minimum = 1e-4; % Derivative filter time constant strictly positive

%% Feedback loop

% Define analysis points for output and control input
AP_y = AnalysisPoint('AP_y');
AP_u = AnalysisPoint('AP_u');

% Create the closed-loop system with the controller and analysis points
CL0 = feedback(G*AP_u*C0, AP_y);

% Define input and output names for the system
CL0.InputName = 'r'; % Reference input
CL0.OutputName = 'y'; % System output

%% Tuning

% Define tuning goal for tracking error
% response time = 2 s, dc error = 0, peak error = 1
Rtrack = TuningGoal.Tracking('r','y', 1, 0, 1);

% Define tuning gain goal for disturbance rejection
Rreject = TuningGoal.Gain('AP_u','y',frd([0.001 1 1], [0 0.3 100]));

% Define tuning gain goal for control input
Rcontrolinput = TuningGoal.Gain('r','AP_u', 80);

% Soft requirements for tuning
SoftReqs = [Rtrack, Rreject, Rcontrolinput];

% Define tuning goal for stability margins
Rmarg = TuningGoal.Margins('AP_y', 20, 60);

% Hard requirements for tuning
HardReqs = [Rmarg];

% Perform tuning
[CL,fSoft] = systune(CL0, SoftReqs, HardReqs);

% Display the tuned PID parameters
showTunable(CL);

%% Verification

% Plot the step response of the closed-loop system
figure;
[y, t] = step(CL);
plot(t, y, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Output');
grid on;
title('Step response from reference to output');

% Plot the tracking goal vs achieved
figure;
viewGoal(Rtrack,CL);
title('Tracking Error as a function of frequency');

% Plot the disturbance rejection goal vs achieved
figure;
viewGoal(Rreject,CL);
title('Disturbance Rejection: Maximum gain as a function of frequency');

% Plot the control input goal vs achieved
figure;
viewGoal(Rcontrolinput,CL);
title('Reference to Control Input: Maximum gain as a function of frequency');

% Plot the stability margins goal vs achieved
figure;
viewGoal(Rmarg,CL);
title('Disk-based stability margins');

% Plot the step response from disturbance to output
figure;
[y, t] = step(getIOTransfer(CL,'AP_u','y'));
plot(t, y, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Output');
grid on;
title('Step response from disturbance to output');

% Plot the step response from reference to control input
figure;
[y, t] = step(getIOTransfer(CL,'r','AP_u'));
plot(t, y, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Control input');
grid on;
title('Step response from reference to control input');
