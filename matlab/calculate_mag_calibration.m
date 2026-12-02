% CALCULATE_MAG_CALIBRATION Fit magnetometer correction coefficients.
%
% Run this script and select irq_events.csv from a calibration recording
% produced from record_compass_test.m
% The recording should cover varied orientations of the assembled device.
% Requires the MathWorks magcal function.
%
% Prints the offset vector, correction matrix and fitted field radius.
% Measurements and offsets remain in native sensor-axis raw counts.

[file, folder] = uigetfile('*.csv', ...
    'Select irq_events.csv from a magnetometer calibration recording');

if isequal(file, 0)
    error('No calibration file selected.');
end

Tcal = readtable(fullfile(folder, file));

% Select fresh magnetic samples with no additional status flags.
% Source 2 identifies the magnetometer; flag 4 indicates fresh magnetic data.
keep = Tcal.source == 2 & Tcal.flags == 4;

M = [Tcal.v1(keep), Tcal.v2(keep), Tcal.v3(keep)];

% Exclude rows containing missing or non-finite values.
M = M(all(isfinite(M), 2), :);

% Fit an offset and symmetric correction matrix.
[A_new, b_new, fieldRadius_new] = magcal(M, 'sym');

% Apply the same row-vector convention used by the firmware.
Mcorrected = (M - b_new) * A_new;

% Calculate the coefficient of variation of the corrected magnitude.
% This describes the fitting data, not independent validation performance.
r = vecnorm(Mcorrected, 2, 2);
variation_pct = 100 * std(r, 0) / mean(r);

% Display sufficient precision for transferring coefficients to the firmware.
format long g

fprintf('Calibration samples: %d\n', size(M, 1));

disp('Offset b_new (raw counts):');
disp(b_new);

disp('Correction matrix A_new:');
disp(A_new);

fprintf('Fitted radius: %.9f raw counts\n', fieldRadius_new);
fprintf('Corrected magnitude variation: %.6f %%\n', variation_pct);