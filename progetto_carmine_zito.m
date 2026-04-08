clear; clc; close all;

% 1. Physical and simulaion parameters (taken from datasheet of BarrettHand BH8-280)
Mu_Friction = 0.8;          % Friction coefficient
Max_Grip_Force = 20.0;      % 20N Max (Max gripping force)
Initial_Grip_Force = 2.0;   % Initial Pre-load (Base gripping force)
N_samples = 4000;           % Temporal samples (software cycles)
Noise_Level = 0.08;         % Sensor reading noise
Motor_Tau = 0.15;           % Motor dynamics (inertia and delay of the actuators)
Window_Size = 5;            % Time window for moving average and derivative
rng(42);                    % I fixed the seed for reproducibility purposes

class_names = {'Stable', 'IncipientSlip', 'GrossSlip'};

%% 2. SVM Training, taking as input 4 features
fprintf('>> 1. Generating Training Dataset \n');
N_train = 6000;
Tr_Grip = rand(N_train, 1) * Max_Grip_Force;
Tr_Load = rand(N_train, 1) * 15; 

% Ratio used for slip detection 
Tr_Ratio = Tr_Load ./ (Mu_Friction .* Tr_Grip + 1e-6);
Tr_Labels = strings(N_train, 1);

% Static features (Non-linear to emulate elastomer deformation)
Tr_F1 = Tr_Ratio + 0.3 * Tr_Ratio.^2 + randn(N_train, 1) * Noise_Level; % Peripheral
Tr_F2 = 0.4 * Tr_Ratio + randn(N_train, 1) * Noise_Level;               % Central
Tr_F3 = abs(Tr_F1 - Tr_F2);                                             % Divergence

% Dynamic feature: Rate of change (Simulated derivative for training)
Tr_F4 = zeros(N_train, 1); 
for k = 1:N_train
    if Tr_Ratio(k) > 0.8
        Tr_F4(k) = 0.5 + randn * Noise_Level * 2; 
    else
        Tr_F4(k) = 0.05 + randn * Noise_Level * 0.5; 
    end
end

Training_Matrix = [Tr_F1, Tr_F2, Tr_F3, Tr_F4]; 

% Ground Truth Labeling
for k = 1:N_train
    if Tr_Ratio(k) >= 1.0
        Tr_Labels(k) = "GrossSlip";
    elseif Tr_Ratio(k) >= 0.75
        Tr_Labels(k) = "IncipientSlip";
    else
        Tr_Labels(k) = "Stable";
    end
end
Tr_Labels = categorical(Tr_Labels, class_names);

% Train the classifier (Multiclass SVM)
SVM_Model = fitcecoc(Training_Matrix, Tr_Labels);
fprintf('>> SVM Trained on 4D Space \n');

%% 3. Generating external load profiles (Tangential disturbance) 
t = linspace(0, 10, N_samples)';
Ramp = linspace(0.5, 12, N_samples)';
Disturbance = 2 * sin(1.5 * t) + 1.5 * sin(5 * t); % this simulates oscilltions of the object
Force_Tangential_Input = max(0.5, Ramp + Disturbance);

%% 4. Executing scenarios
buffer_f3 = zeros(Window_Size, 1);
prev_f3_filtered = 0;

% Scenario B: HYBRID CONTROL (SVM + PI + DSP + Dynamics)
Actual_Grip = Initial_Grip_Force; 
Target_Grip = Initial_Grip_Force; 
Grip_Ctrl = zeros(N_samples, 1);
Matrix_Ctrl = zeros(N_samples, 4); 
Labels_Pred_Ctrl = categorical(strings(N_samples, 1), class_names);
True_Labels_Ctrl = strings(N_samples, 1);

Integral_Err = 0;
Kp = 12.0; Ki = 0.8; Leak_Rate = 0.04; 
Target_Diff = 0.45; 

fprintf('>> 2. Starting Hybrid Control Loop on dynamic force profile \n');

for i = 1:N_samples
    % Physics
    phys_ratio = Force_Tangential_Input(i) / (Mu_Friction * Actual_Grip + 1e-6);
    if phys_ratio >= 1.0
        True_Labels_Ctrl(i) = "GrossSlip";
    elseif phys_ratio >= 0.75
        True_Labels_Ctrl(i) = "IncipientSlip";
    else
        True_Labels_Ctrl(i) = "Stable";
    end
    
    % Raw sensor reading
    f1_raw = max(0, phys_ratio + 0.3 * phys_ratio^2 + randn * Noise_Level);
    f2_raw = max(0, 0.4 * phys_ratio + randn * Noise_Level);
    f3_raw = abs(f1_raw - f2_raw);
    
    % Digital Signal Processing (DSP)
    buffer_f3 = [buffer_f3(2:end); f3_raw];
    f3_filtered = mean(buffer_f3);
    f4_deriv = abs(f3_filtered - prev_f3_filtered);
    prev_f3_filtered = f3_filtered;
    
    Matrix_Ctrl(i, :) = [f1_raw, f2_raw, f3_filtered, f4_deriv];
    
    % SVM Pprediction in the loop
    current_state = predict(SVM_Model, Matrix_Ctrl(i, :));
    Labels_Pred_Ctrl(i) = current_state;
    
    % State Machine + PI control
    if current_state == "Stable"
        Target_Grip = Target_Grip - Leak_Rate;
        Integral_Err = max(0, Integral_Err - 0.05); 
        
    elseif current_state == "IncipientSlip"
        err = f3_filtered - Target_Diff; 
        Integral_Err = Integral_Err + err;
        Target_Grip = Target_Grip + (Kp * err) + (Ki * Integral_Err);
        
    elseif current_state == "GrossSlip"
        Target_Grip = Target_Grip + 3.0; 
    end
    
    Target_Grip = max(Initial_Grip_Force, min(Target_Grip, Max_Grip_Force));
    Actual_Grip = (1 - Motor_Tau) * Actual_Grip + (Motor_Tau) * Target_Grip;
    Grip_Ctrl(i) = Actual_Grip;
end

% Scenario A: BASELINE (without control) 
Grip_Base = ones(N_samples, 1) * 5.0; 
Matrix_Base = zeros(N_samples, 4);
True_Labels_Base = strings(N_samples, 1);
buffer_f3_base = zeros(Window_Size, 1);
prev_f3_base = 0;

for i = 1:N_samples
    phys_ratio = Force_Tangential_Input(i) / (Mu_Friction * Grip_Base(i) + 1e-6);
    if phys_ratio >= 1.0, True_Labels_Base(i) = "GrossSlip";
    elseif phys_ratio >= 0.75, True_Labels_Base(i) = "IncipientSlip";
    else, True_Labels_Base(i) = "Stable"; end
    
    f1_raw = max(0, phys_ratio + 0.3 * phys_ratio^2 + randn * Noise_Level);
    f2_raw = max(0, 0.4 * phys_ratio + randn * Noise_Level);
    f3_raw = abs(f1_raw - f2_raw);
    
    buffer_f3_base = [buffer_f3_base(2:end); f3_raw];
    f3_filt = mean(buffer_f3_base);
    f4_deriv = abs(f3_filt - prev_f3_base);
    prev_f3_base = f3_filt;
    
    Matrix_Base(i, :) = [f1_raw, f2_raw, f3_filt, f4_deriv];
end
Labels_Pred_Base = predict(SVM_Model, Matrix_Base);
True_Labels_Base = categorical(True_Labels_Base, class_names);
True_Labels_Ctrl = categorical(True_Labels_Ctrl, class_names);

fprintf('>> Simulation Completed.\n\n');

%% Plotting
fig = figure('Name', 'BarrettHand Simulation (4 Inputs)', 'Color', 'w', 'Position', [100, 50, 800, 900]);
colors = [0 0.7 0; 1 0.5 0; 0.8 0 0]; 

% Plot 1: Control
ax1 = subplot(3,1,1); hold on;
plot(Force_Tangential_Input, 'Color', [0.6 0.1 0.6], 'LineStyle', ':', 'LineWidth', 2, 'DisplayName', 'External Load (Disturbance)'); 
gscatter(1:N_samples, Matrix_Ctrl(:,3), Labels_Pred_Ctrl, colors, 'o+x', 4);
title('1. SVM (4 Inputs, Dynamic) - WITH PI Control');
ylabel('Pin Divergence'); 
legend('Location','northwest'); 

% Plot 2: Motor Force vs Disturbances
ax2 = subplot(3,1,2); hold on;
fill([1:N_samples, N_samples:-1:1]', ...
     [Grip_Ctrl; zeros(size(Grip_Ctrl))], [0.85 0.9 1], 'EdgeColor', 'none', 'FaceAlpha', 0.8, 'DisplayName', 'Grip Force Area');
plot(1:N_samples, Grip_Ctrl, 'b', 'LineWidth', 2, 'DisplayName', 'Grip Force (Motor Effort)'); 
plot(1:N_samples, Force_Tangential_Input, 'Color', [0.6 0.1 0.6], 'LineWidth', 2, 'LineStyle', '-.', 'DisplayName', 'External Load (Disturbance)');
yline(Initial_Grip_Force, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Pre-load (Initial Force)'); 
title('2. BarrettHand Force Response to Tangential Disturbances');
ylabel('Force [N]');
legend('Location','northwest');

% Plot 3: Baseline
ax3 = subplot(3,1,3); hold on;
plot(Force_Tangential_Input, 'Color', [0.6 0.1 0.6], 'LineStyle', ':', 'LineWidth', 2, 'DisplayName', 'External Load (Disturbance)');
gscatter(1:N_samples, Matrix_Base(:,3), Labels_Pred_Base, colors, 'o+x', 4);
title('3. SVM Baseline - CONSTANT FORCE (Grasp Failure)');
xlabel('Time Samples'); 
ylabel('Pin Divergence'); 
legend('Location','northwest');

% Apply standard grid and limits
for ax = [ax1, ax2, ax3]
    grid(ax, 'on');
    xlim(ax, [1, N_samples]);
end
ylim(ax1, [0 1.5]);
ylim(ax2, [0 20]); 
ylim(ax3, [0 2.5]);

%% 6. Confusion Matrices
[C_Base, ~] = confusionmat(True_Labels_Base, Labels_Pred_Base, 'Order', class_names);
[C_Ctrl, ~] = confusionmat(True_Labels_Ctrl, Labels_Pred_Ctrl, 'Order', class_names);

fprintf('=== CONFUSION MATRIX RESULTS (4-FEATURES) ===\n');
fprintf('>>> BASELINE (Gross Slip inevitable on disturbance peaks):\n'); disp(C_Base);
fprintf('>>> HYBRID CONTROL (AI prevents dropping the object):\n'); disp(C_Ctrl);