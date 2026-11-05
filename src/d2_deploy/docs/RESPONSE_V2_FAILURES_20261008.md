# V2 Per-Case Failure Records (2026-10-08)

> Historical record: results, parameters, and commands apply to the dates and scenarios recorded here. See [Field Operations](OPERATIONS_CN.md) for current procedures and the [Onboard Baseline](CURRENT_STATE_CN.md) for current configuration and validation scope. Original acceptance conclusions are retained, not presented as current full-scope acceptance.

All failures are retained without relaxing original physical criteria. Common old/new comparisons use the same release times. The full high-speed matrix has different startup duration from older historical reports; no per-case new/fixed claims are inferred from that comparison.

## common-v1: 9 Failures

| Velocity x/y/yaw | Action | Friction | Delay ms | Release Time s | Failure Reason | Limit Violation rad | Tilt ° | Settling Start/Confirmation s |
|---|---|---:|---:|---:|---|---:|---:|---|
| [1, 0, 0] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0524 | 9.90 | 0.275/0.575 |
| [-1, 0, 0] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0571 | 6.91 | 0.280/0.580 |
| [0, 0.5, 0] | lie | 1 | 0 | 13 | Joint-limit violation >0.05rad | 0.0515 | 3.79 | 0.255/0.555 |
| [0, 0.5, 0] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0550 | 3.92 | 0.265/0.565 |
| [0, -0.5, 0] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0510 | 7.42 | 0.250/0.550 |
| [0, -0.5, 0] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0531 | 6.22 | 0.265/0.565 |
| [0, 0, 1] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0529 | 3.86 | 0.230/0.530 |
| [0, 0, 1] | lie | 1 | 10 | 13.16 | Joint-limit violation >0.05rad | 0.0560 | 3.65 | 0.215/0.515 |
| [0, 0, 1] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0513 | 5.30 | 0.220/0.520 |

## common-v2: 10 Failures

| Velocity x/y/yaw | Action | Friction | Delay ms | Release Time s | Failure Reason | Limit Violation rad | Tilt ° | Settling Start/Confirmation s |
|---|---|---:|---:|---:|---|---:|---:|---|
| [-1, 0, 0] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0557 | 4.00 | 0.460/0.760 |
| [-1, 0, 0] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0550 | 3.76 | 0.455/0.755 |
| [0, -0.5, 0] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0510 | 4.06 | 0.430/0.730 |
| [0, -0.5, 0] | lie | 1 | 10 | 13.16 | Joint-limit violation >0.05rad | 0.0547 | 3.53 | 0.425/0.725 |
| [0, 0, 1] | lie | 1 | 0 | 13 | Joint-limit violation >0.05rad | 0.0542 | 3.14 | 0.405/0.705 |
| [0, 0, 1] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0574 | 3.60 | 0.400/0.700 |
| [0, 0, 1] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0568 | 3.39 | 0.400/0.700 |
| [0, 0, -1] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0528 | 4.66 | 0.380/0.680 |
| [0, 0, -1] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0502 | 3.99 | 0.410/0.710 |
| [0.5, 0.25, 0.5] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0552 | 3.04 | 0.320/0.620 |

## full-v2: 142 Failures

| Velocity x/y/yaw | Action | Friction | Delay ms | Release Time s | Failure Reason | Limit Violation rad | Tilt ° | Settling Start/Confirmation s |
|---|---|---:|---:|---:|---|---:|---:|---|
| [2, 0, 0] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0503 | 3.10 | 0.820/1.120 |
| [2, 0, 0] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0532 | 4.48 | 0.800/1.100 |
| [2, 0, 0] | lie | 1 | 20 | 13.32 | Joint-limit violation >0.05rad | 0.0521 | 4.50 | 0.805/1.105 |
| [0, 1, 0] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0519 | 5.30 | 0.755/1.055 |
| [0, 1, 0] | lie | 1 | 10 | 13.32 | Joint-limit violation >0.05rad | 0.0548 | 5.26 | 0.765/1.065 |
| [0, 1, 0] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0554 | 5.17 | 0.765/1.065 |
| [0, -1, 0] | lie | 1 | 0 | 13 | Joint-limit violation >0.05rad | 0.0523 | 5.85 | 0.765/1.065 |
| [0, -1, 0] | lie | 1 | 0 | 13.32 | Joint-limit violation >0.05rad | 0.0521 | 6.66 | 0.785/1.085 |
| [0, -1, 0] | lie | 1 | 10 | 13 | Joint-limit violation >0.05rad | 0.0531 | 3.71 | 0.785/1.085 |
| [0, -1, 0] | lie | 1 | 10 | 13.16 | Joint-limit violation >0.05rad | 0.0500 | 5.39 | 0.770/1.070 |
| [0, -1, 0] | lie | 1 | 10 | 13.32 | Joint-limit violation >0.05rad | 0.0539 | 4.10 | 0.780/1.080 |
| [0, -1, 0] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0552 | 3.96 | 0.790/1.090 |
| [0, -1, 0] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0536 | 3.81 | 0.755/1.055 |
| [0, -1, 0] | lie | 1 | 20 | 13.32 | Joint-limit violation >0.05rad | 0.0548 | 4.74 | 0.760/1.060 |
| [0, 0, 2] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0515 | 4.97 | 0.690/0.990 |
| [0, 0, 2] | lie | 1 | 20 | 13.32 | Joint-limit violation >0.05rad | 0.0578 | 3.61 | 0.750/1.050 |
| [0, 0, -2] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0531 | 3.40 | 0.735/1.035 |
| [1, 0.5, 1] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0517 | 4.21 | 0.475/0.775 |
| [1, 0.5, 1] | lie | 1 | 0 | 13.32 | Joint-limit violation >0.05rad | 0.0505 | 2.66 | 0.465/0.765 |
| [1, 0.5, 1] | lie | 1 | 10 | 13.16 | Joint-limit violation >0.05rad | 0.0529 | 3.63 | 0.470/0.770 |
| [1, 0.5, 1] | lie | 1 | 10 | 13.32 | Joint-limit violation >0.05rad | 0.0542 | 7.32 | 0.840/1.140 |
| [1, 0.5, 1] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0543 | 3.94 | 0.475/0.775 |
| [-2, -1, -2] | release | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 19.82 | 1.285/1.585 |
| [-2, -1, -2] | reverse | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 19.82 | -1.000/-1.000 |
| [-2, -1, -2] | reverse | 0.6 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0522 | 12.46 | 0.845/1.145 |
| [-2, -1, -2] | stand | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 19.82 | 1.285/1.585 |
| [-2, -1, -2] | lie | 0.6 | 10 | 13.32 | Non-foot contact | 0.0225 | 19.82 | 1.285/1.585 |
| [2, -1, -2] | release | 0.6 | 0 | 13 | Non-foot contact | 0.0000 | 6.47 | 0.815/1.115 |
| [2, -1, -2] | release | 0.6 | 0 | 13.16 | Non-foot contact | 0.0000 | 6.74 | 0.825/1.125 |
| [2, -1, -2] | release | 0.6 | 0 | 13.32 | Non-foot contact | 0.0000 | 6.25 | 0.820/1.120 |
| [2, -1, -2] | release | 0.6 | 10 | 13 | Non-foot contact | 0.0000 | 8.77 | 0.835/1.135 |
| [2, -1, -2] | release | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 7.90 | 0.835/1.135 |
| [2, -1, -2] | release | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 8.89 | 0.840/1.140 |
| [2, -1, -2] | release | 1 | 0 | 13 | Non-foot contact | 0.0000 | 7.47 | 0.845/1.145 |
| [2, -1, -2] | release | 1 | 0 | 13.16 | Non-foot contact | 0.0000 | 7.28 | 0.815/1.115 |
| [2, -1, -2] | release | 1 | 0 | 13.32 | Non-foot contact | 0.0000 | 6.94 | 0.845/1.145 |
| [2, -1, -2] | release | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.57 | 0.845/1.145 |
| [2, -1, -2] | release | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 7.31 | 0.795/1.095 |
| [2, -1, -2] | release | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 9.03 | 0.860/1.160 |
| [2, -1, -2] | reverse | 0.6 | 0 | 13 | Non-foot contact | 0.0000 | 9.97 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 0.6 | 0 | 13.16 | Non-foot contact | 0.0000 | 10.17 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 0.6 | 0 | 13.32 | Non-foot contact | 0.0000 | 9.90 | 0.820/1.120 |
| [2, -1, -2] | reverse | 0.6 | 10 | 13 | Non-foot contact | 0.0000 | 9.44 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 9.44 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 9.36 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 1 | 0 | 13 | Non-foot contact | 0.0000 | 9.71 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 1 | 0 | 13.16 | Non-foot contact | 0.0000 | 9.75 | 0.815/1.115 |
| [2, -1, -2] | reverse | 1 | 0 | 13.32 | Non-foot contact | 0.0000 | 9.71 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.57 | -1.000/-1.000 |
| [2, -1, -2] | reverse | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 9.39 | 0.795/1.095 |
| [2, -1, -2] | reverse | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 9.40 | -1.000/-1.000 |
| [2, -1, -2] | stand | 0.6 | 0 | 13 | Non-foot contact | 0.0000 | 6.47 | 0.815/1.115 |
| [2, -1, -2] | stand | 0.6 | 0 | 13.16 | Non-foot contact | 0.0000 | 6.74 | 0.825/1.125 |
| [2, -1, -2] | stand | 0.6 | 0 | 13.32 | Non-foot contact | 0.0000 | 6.25 | 0.820/1.120 |
| [2, -1, -2] | stand | 0.6 | 10 | 13 | Non-foot contact | 0.0000 | 8.77 | 0.835/1.135 |
| [2, -1, -2] | stand | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 7.90 | 0.835/1.135 |
| [2, -1, -2] | stand | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 8.89 | 0.840/1.140 |
| [2, -1, -2] | stand | 1 | 0 | 13 | Non-foot contact | 0.0000 | 7.47 | 0.845/1.145 |
| [2, -1, -2] | stand | 1 | 0 | 13.16 | Non-foot contact | 0.0000 | 7.28 | 0.815/1.115 |
| [2, -1, -2] | stand | 1 | 0 | 13.32 | Non-foot contact | 0.0000 | 6.94 | 0.845/1.145 |
| [2, -1, -2] | stand | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.57 | 0.845/1.145 |
| [2, -1, -2] | stand | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 7.31 | 0.795/1.095 |
| [2, -1, -2] | stand | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 9.03 | 0.860/1.160 |
| [2, -1, -2] | lie | 0.6 | 0 | 13 | Non-foot contact | 0.0282 | 6.47 | 0.815/1.115 |
| [2, -1, -2] | lie | 0.6 | 0 | 13.16 | Non-foot contact | 0.0259 | 6.74 | 0.825/1.125 |
| [2, -1, -2] | lie | 0.6 | 0 | 13.32 | Non-foot contact | 0.0290 | 6.25 | 0.820/1.120 |
| [2, -1, -2] | lie | 0.6 | 10 | 13 | Non-foot contact | 0.0291 | 8.77 | 0.835/1.135 |
| [2, -1, -2] | lie | 0.6 | 10 | 13.16 | Non-foot contact | 0.0250 | 7.90 | 0.835/1.135 |
| [2, -1, -2] | lie | 0.6 | 10 | 13.32 | Non-foot contact | 0.0289 | 8.89 | 0.840/1.140 |
| [2, -1, -2] | lie | 1 | 0 | 13 | Joint-limit violation >0.05rad; Non-foot contact | 0.0506 | 7.47 | 0.845/1.145 |
| [2, -1, -2] | lie | 1 | 0 | 13.16 | Non-foot contact | 0.0292 | 7.28 | 0.815/1.115 |
| [2, -1, -2] | lie | 1 | 0 | 13.32 | Joint-limit violation >0.05rad; Non-foot contact | 0.0504 | 6.94 | 0.845/1.145 |
| [2, -1, -2] | lie | 1 | 10 | 13 | Non-foot contact | 0.0388 | 9.57 | 0.845/1.145 |
| [2, -1, -2] | lie | 1 | 10 | 13.16 | Non-foot contact | 0.0374 | 7.31 | 0.795/1.095 |
| [2, -1, -2] | lie | 1 | 10 | 13.32 | Non-foot contact | 0.0333 | 9.03 | 0.860/1.160 |
| [-2, 1, -2] | reverse | 0.6 | 10 | 13 | Non-foot contact | 0.0000 | 10.48 | 0.845/1.145 |
| [-2, 1, -2] | reverse | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 20.33 | -1.000/-1.000 |
| [-2, 1, -2] | reverse | 0.6 | 20 | 13 | Non-foot contact | 0.0000 | 15.94 | -1.000/-1.000 |
| [-2, 1, -2] | reverse | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 13.41 | -1.000/-1.000 |
| [-2, 1, -2] | reverse | 1 | 20 | 13 | Non-foot contact | 0.0000 | 13.20 | -1.000/-1.000 |
| [-2, 1, -2] | lie | 1 | 0 | 13.32 | Joint-limit violation >0.05rad | 0.0515 | 14.26 | 0.975/1.275 |
| [-2, 1, -2] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0527 | 13.20 | 1.045/1.345 |
| [2, 1, -2] | lie | 1 | 0 | 13.32 | Joint-limit violation >0.05rad | 0.0505 | 7.10 | 0.805/1.105 |
| [-2, -1, 2] | lie | 1 | 0 | 13 | Joint-limit violation >0.05rad | 0.0536 | 11.33 | 0.880/1.180 |
| [-2, -1, 2] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0506 | 9.08 | 0.840/1.140 |
| [2, -1, 2] | release | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 9.48 | 0.855/1.155 |
| [2, -1, 2] | release | 0.6 | 20 | 13 | Non-foot contact | 0.0000 | 9.12 | 0.860/1.160 |
| [2, -1, 2] | release | 0.6 | 20 | 13.16 | Non-foot contact | 0.0000 | 8.88 | 0.830/1.130 |
| [2, -1, 2] | release | 0.6 | 20 | 13.32 | Non-foot contact | 0.0000 | 8.38 | 0.815/1.115 |
| [2, -1, 2] | release | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.27 | 0.835/1.135 |
| [2, -1, 2] | release | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 8.80 | 0.825/1.125 |
| [2, -1, 2] | release | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 8.89 | 0.840/1.140 |
| [2, -1, 2] | release | 1 | 20 | 13 | Non-foot contact | 0.0000 | 8.90 | 0.805/1.105 |
| [2, -1, 2] | release | 1 | 20 | 13.16 | Non-foot contact | 0.0000 | 8.12 | 0.795/1.095 |
| [2, -1, 2] | release | 1 | 20 | 13.32 | Non-foot contact | 0.0000 | 8.46 | 0.815/1.115 |
| [2, -1, 2] | reverse | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 9.48 | -1.000/-1.000 |
| [2, -1, 2] | reverse | 0.6 | 20 | 13 | Non-foot contact | 0.0000 | 9.12 | 0.860/1.160 |
| [2, -1, 2] | reverse | 0.6 | 20 | 13.16 | Non-foot contact | 0.0000 | 8.88 | 0.830/1.130 |
| [2, -1, 2] | reverse | 0.6 | 20 | 13.32 | Non-foot contact | 0.0000 | 9.27 | 0.815/1.115 |
| [2, -1, 2] | reverse | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.27 | -1.000/-1.000 |
| [2, -1, 2] | reverse | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 8.80 | 0.825/1.125 |
| [2, -1, 2] | reverse | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 8.89 | -1.000/-1.000 |
| [2, -1, 2] | reverse | 1 | 20 | 13 | Non-foot contact | 0.0000 | 9.99 | 0.805/1.105 |
| [2, -1, 2] | reverse | 1 | 20 | 13.16 | Non-foot contact | 0.0000 | 10.09 | 0.795/1.095 |
| [2, -1, 2] | reverse | 1 | 20 | 13.32 | Non-foot contact | 0.0000 | 10.29 | 0.815/1.115 |
| [2, -1, 2] | stand | 0.6 | 10 | 13.16 | Non-foot contact | 0.0000 | 9.48 | 0.855/1.155 |
| [2, -1, 2] | stand | 0.6 | 20 | 13 | Non-foot contact | 0.0000 | 9.12 | 0.860/1.160 |
| [2, -1, 2] | stand | 0.6 | 20 | 13.16 | Non-foot contact | 0.0000 | 8.88 | 0.830/1.130 |
| [2, -1, 2] | stand | 0.6 | 20 | 13.32 | Non-foot contact | 0.0000 | 8.38 | 0.815/1.115 |
| [2, -1, 2] | stand | 1 | 10 | 13 | Non-foot contact | 0.0000 | 9.27 | 0.835/1.135 |
| [2, -1, 2] | stand | 1 | 10 | 13.16 | Non-foot contact | 0.0000 | 8.80 | 0.825/1.125 |
| [2, -1, 2] | stand | 1 | 10 | 13.32 | Non-foot contact | 0.0000 | 8.89 | 0.840/1.140 |
| [2, -1, 2] | stand | 1 | 20 | 13 | Non-foot contact | 0.0000 | 8.90 | 0.805/1.105 |
| [2, -1, 2] | stand | 1 | 20 | 13.16 | Non-foot contact | 0.0000 | 8.12 | 0.795/1.095 |
| [2, -1, 2] | stand | 1 | 20 | 13.32 | Non-foot contact | 0.0000 | 8.46 | 0.815/1.115 |
| [2, -1, 2] | lie | 0.6 | 10 | 13.16 | Non-foot contact | 0.0288 | 9.48 | 0.855/1.155 |
| [2, -1, 2] | lie | 0.6 | 20 | 13 | Non-foot contact | 0.0278 | 9.12 | 0.860/1.160 |
| [2, -1, 2] | lie | 0.6 | 20 | 13.16 | Non-foot contact | 0.0279 | 8.88 | 0.830/1.130 |
| [2, -1, 2] | lie | 0.6 | 20 | 13.32 | Non-foot contact | 0.0279 | 8.38 | 0.815/1.115 |
| [2, -1, 2] | lie | 1 | 10 | 13 | Non-foot contact | 0.0394 | 9.27 | 0.835/1.135 |
| [2, -1, 2] | lie | 1 | 10 | 13.16 | Non-foot contact | 0.0260 | 8.80 | 0.825/1.125 |
| [2, -1, 2] | lie | 1 | 10 | 13.32 | Non-foot contact | 0.0371 | 8.89 | 0.840/1.140 |
| [2, -1, 2] | lie | 1 | 20 | 13 | Non-foot contact | 0.0301 | 8.90 | 0.805/1.105 |
| [2, -1, 2] | lie | 1 | 20 | 13.16 | Non-foot contact | 0.0348 | 8.12 | 0.795/1.095 |
| [2, -1, 2] | lie | 1 | 20 | 13.32 | Non-foot contact | 0.0371 | 8.46 | 0.815/1.115 |
| [-2, 1, 2] | reverse | 0.6 | 0 | 13 | Non-foot contact | 0.0000 | 8.82 | -1.000/-1.000 |
| [-2, 1, 2] | reverse | 0.6 | 0 | 13.16 | Non-foot contact | 0.0000 | 10.00 | -1.000/-1.000 |
| [-2, 1, 2] | reverse | 0.6 | 10 | 13.32 | Non-foot contact | 0.0000 | 9.36 | 0.830/1.130 |
| [-2, 1, 2] | reverse | 1 | 0 | 13.32 | Non-foot contact | 0.0000 | 9.07 | -1.000/-1.000 |
| [-2, 1, 2] | reverse | 1 | 20 | 13.16 | Non-foot contact | 0.0296 | 11.48 | 0.800/1.100 |
| [-2, 1, 2] | reverse | 1 | 20 | 13.32 | Joint-limit violation >0.05rad | 0.0544 | 12.58 | -1.000/-1.000 |
| [-2, 1, 2] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0506 | 13.36 | 0.915/1.215 |
| [-2, 1, 2] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0579 | 11.48 | 0.800/1.100 |
| [-2, 1, 2] | lie | 1 | 20 | 13.32 | Joint-limit violation >0.05rad | 0.0521 | 12.58 | 0.920/1.220 |
| [2, 1, 2] | release | 0.6 | 0 | 13.32 | feedback safety code 4 RR_hip_joint q=-1.058436 dq=-1.692500 tau=1.366198 temperature=25.000000; Settling not confirmed within 3 seconds | 0.0084 | 14.90 | -1.000/-1.000 |
| [2, 1, 2] | reverse | 0.6 | 0 | 13.32 | feedback safety code 4 RR_hip_joint q=-1.058281 dq=-2.442723 tau=1.423355 temperature=25.000000; Complete state transition failed | 0.0083 | 14.89 | -1.000/-1.000 |
| [2, 1, 2] | stand | 0.6 | 0 | 13.32 | feedback safety code 4 RR_hip_joint q=-1.058436 dq=-1.692500 tau=1.366198 temperature=25.000000; Complete state transition failed; Settling not confirmed within 3 seconds | 0.0084 | 14.90 | -1.000/-1.000 |
| [2, 1, 2] | lie | 0.6 | 0 | 13.32 | feedback safety code 4 RR_hip_joint q=-1.058436 dq=-1.692500 tau=1.366198 temperature=25.000000; Complete state transition failed; Settling not confirmed within 3 seconds | 0.0084 | 14.90 | -1.000/-1.000 |
| [2, 1, 2] | lie | 1 | 0 | 13.16 | Joint-limit violation >0.05rad | 0.0544 | 10.00 | 0.795/1.095 |
| [2, 1, 2] | lie | 1 | 10 | 13.32 | Joint-limit violation >0.05rad | 0.0549 | 12.29 | 0.845/1.145 |
| [2, 1, 2] | lie | 1 | 20 | 13 | Joint-limit violation >0.05rad | 0.0555 | 12.24 | 0.780/1.080 |
| [2, 1, 2] | lie | 1 | 20 | 13.16 | Joint-limit violation >0.05rad | 0.0515 | 20.27 | 1.055/1.355 |

## historical-v2: 0 Failures

| Velocity x/y/yaw | Action | Friction | Delay ms | Release Time s | Failure Reason | Limit Violation rad | Tilt ° | Settling Start/Confirmation s |
|---|---|---:|---:|---:|---|---:|---:|---|
