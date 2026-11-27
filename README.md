# Large-Object System Identification

Tested with MATLAB R2021a. Run MATLAB from the repository root.

## Wheelbarrow

```matlab
run('wheelbarrow/build_data.m')
```

```matlab
% CAD evaluation
result_name = 'cad';
phi0 = [45; -0.0621; 0.4998; 0.0004; 14.908009; 1.26594565; 14.54954; 1.4519911; 0.0057178; -0.0081964];
run('wheelbarrow/evaluate_model.m')
```

```matlab
% CAD-regularized fit
result_name = 'cad_fit';
phi0 = [45; -0.0621; 0.4998; 0.0004; 14.908009; 1.26594565; 14.54954; 1.4519911; 0.0057178; -0.0081964];
lambda = 100;
run('wheelbarrow/run_regression.m')
```

```matlab
% Unregularized fit
result_name = 'unregularized';
phi0 = [45; -0.0621; 0.4998; 0.0004; 14.908009; 1.26594565; 14.54954; 1.4519911; 0.0057178; -0.0081964];
lambda = 0;
run('wheelbarrow/run_regression.m')
```

```matlab
% Perturbed-CAD evaluation
result_name = 'augmented_cad';
phi0 = [45; -0.0121; 0.5498; 0.2004; 19.993559; 3.17929565; 17.52794025; 0.3546661; 0.1137178; -4.9572964];
run('wheelbarrow/evaluate_model.m')
```

```matlab
% Perturbed-CAD-regularized fit
result_name = 'augmented_fit';
phi0 = [45; -0.0121; 0.5498; 0.2004; 19.993559; 3.17929565; 17.52794025; 0.3546661; 0.1137178; -4.9572964];
lambda = 100;
run('wheelbarrow/run_regression.m')
```

```matlab
run('wheelbarrow/tikz/export_results_for_tikz.m')
```

```matlab
run('wheelbarrow/plots/plot_results.m')
```

```powershell
powershell -ExecutionPolicy Bypass -File wheelbarrow/tikz/render.ps1
```

## Door

```matlab
run('door/data/build_data.m')
```

```matlab
% Cubic spring, zoned damping
addpath('door/run_regression', 'door/forward_simulation')
run_regression_cubic_zoned()
forward_simulations('cubic_zoned')
```

```matlab
% Linear spring, zoned damping
addpath('door/run_regression', 'door/forward_simulation')
run_regression_linear_zoned()
forward_simulations('linear_zoned')
```

```matlab
% Cubic spring, constant damping
addpath('door/run_regression', 'door/forward_simulation')
run_regression_cubic_constant()
forward_simulations('cubic_constant')
```

```matlab
% Linear spring, constant damping
addpath('door/run_regression', 'door/forward_simulation')
run_regression_linear_constant()
forward_simulations('linear_constant')
```

```matlab
run('door/plots/plot_results.m')
```

## Handles

```matlab
run('handles/build_data.m')
```

### Wheelbarrow handle

```matlab
% CAD evaluation
handle_name = 'wb';
result_name = 'wb_cad';
phi0 = [0.90; 0; 0; 0.075; 0.006765; 0.006765; 0.000180; 0; 0; 0];
run('handles/evaluate_model.m')
```

```matlab
% CAD-regularized fit
handle_name = 'wb';
result_name = 'wb_cad_fit';
phi0 = [0.90; 0; 0; 0.075; 0.006765; 0.006765; 0.000180; 0; 0; 0];
lambda = 10;
run('handles/run_regression.m')
```

```matlab
% Unregularized fit
handle_name = 'wb';
result_name = 'wb_unregularized';
phi0 = [0.90; 0; 0; 0.075; 0.006765; 0.006765; 0.000180; 0; 0; 0];
lambda = 0;
run('handles/run_regression.m')
```

```matlab
% Perturbed-CAD evaluation
handle_name = 'wb';
result_name = 'wb_augmented_cad';
phi0 = [2.00; 0; 0.075; 0.150; 0.060033333; 0.048783333; 0.011650; 0; 0; -0.022500];
run('handles/evaluate_model.m')
```

```matlab
% Perturbed-CAD-regularized fit
handle_name = 'wb';
result_name = 'wb_augmented_fit';
phi0 = [2.00; 0; 0.075; 0.150; 0.060033333; 0.048783333; 0.011650; 0; 0; -0.022500];
lambda = 10;
run('handles/run_regression.m')
```

### Door handle

```matlab
% CAD evaluation
handle_name = 'door';
result_name = 'door_cad';
phi0 = [1.50; 0; 0; 0.020; 0.006450; 0.006450; 0.011400; 0.005550; 0; 0];
run('handles/evaluate_model.m')
```

```matlab
% CAD-regularized fit
handle_name = 'door';
result_name = 'door_cad_fit';
phi0 = [1.50; 0; 0; 0.020; 0.006450; 0.006450; 0.011400; 0.005550; 0; 0];
lambda = 20;
run('handles/run_regression.m')
```

```matlab
% Unregularized fit
handle_name = 'door';
result_name = 'door_unregularized';
phi0 = [1.50; 0; 0; 0.020; 0.006450; 0.006450; 0.011400; 0.005550; 0; 0];
lambda = 0;
run('handles/run_regression.m')
```

```matlab
% Perturbed-CAD evaluation
handle_name = 'door';
result_name = 'door_augmented_cad';
phi0 = [4.00; 0; 0.075; 0.095; 0.074200; 0.051700; 0.052900; 0.014800; 0; -0.028500];
run('handles/evaluate_model.m')
```

```matlab
% Perturbed-CAD-regularized fit
handle_name = 'door';
result_name = 'door_augmented_fit';
phi0 = [4.00; 0; 0.075; 0.095; 0.074200; 0.051700; 0.052900; 0.014800; 0; -0.028500];
lambda = 20;
run('handles/run_regression.m')
```

## Wheelbarrow marker viewer

```powershell
matlab -batch "run('viewer/export_matlab_data.m')"
python viewer/server.py
```

Open http://127.0.0.1:8000/.
