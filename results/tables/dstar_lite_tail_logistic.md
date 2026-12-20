**Logistic regression of P(penalty > 1.2)** on 4860 D* Lite runs (106 tail runs, base rate 2.18%). Odds ratios per the stated step; 95% CIs from standard errors clustered by query (each query is flown at 3 sensor ranges). Reference stratum: short.

| term | odds_ratio | ci95_low | ci95_high | p | coef | se_cluster | se_naive |
|---|---|---|---|---|---|---|---|
| intercept | 0.002202 | 0.0005967 | 0.008126 | 4.153e-20 | -6.118 | 0.6662 | 0.5712 |
| stratum_medium | 0.6899 | 0.3547 | 1.342 | 0.2741 | -0.3712 | 0.3395 | 0.2355 |
| stratum_long | 0.3232 | 0.1419 | 0.7362 | 0.007161 | -1.129 | 0.42 | 0.3097 |
| density (per +0.2) | 0.9641 | 0.6504 | 1.429 | 0.8555 | -0.03657 | 0.2008 | 0.1305 |
| mean height (per +30 m) | 3.449 | 1.709 | 6.959 | 0.0005462 | 1.238 | 0.3581 | 0.2496 |
| height cv (per +0.5) | 0.9482 | 0.6492 | 1.385 | 0.7833 | -0.05314 | 0.1933 | 0.123 |
| sensor range (per +20 m) | 0.83 | 0.7356 | 0.9364 | 0.002469 | -0.1864 | 0.06156 | 0.08528 |
| blocked fraction (per +0.1) | 1.544 | 1.305 | 1.827 | 4.145e-07 | 0.4346 | 0.08586 | 0.06235 |
