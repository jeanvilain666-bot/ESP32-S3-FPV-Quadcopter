## Automated Flight Certification Report

**Overall Status:** CERTIFIED (ALL PASS) (6/6 checks passed)

| Check | Test Case | Measured Telemetry | Certification Limit | Status |
|---|---|---|---|---|
| CERT-1 | Takeoff Overshoot & Hover Settle | `overshoot=9.2%, settle=2.07s, drift=0.18m` | overshoot < 18%, settle < 2.2s, drift < 0.25m | **PASS** |
| CERT-2 | Vib + Sweeping Resonance + 4m/s Wind + Sag | `max_alt=2.30m, min_vbat=15.02V, settle=(R=0.45,P=2.17 deg)` | alt 1.4-3.2m, vbat 13-15.8V, att err < 6 deg | **PASS** |
| CERT-3 | 10 m/s Crosswind Gust Rejection | `peak_tilt=1.07 deg, min_alt=2.66m, recovery_err=0.57 deg` | peak_tilt < 20 deg, min_alt > 1.4m, recovery < 5 deg | **PASS** |
| CERT-4 | Propwash Descent & Ground Effect | `max_alt=3.68m, final_alt=0.12m, final_tilt=0.11 deg` | max_alt > 2.5m, final_alt < 0.35m, tilt < 8 deg | **PASS** |
| CERT-5 | CRSF Link-Loss Failsafe Cut | `failsafe_latency=251ms, post_cut_motor=0.0000` | latency <= 255ms, motor < 0.01 | **PASS** |
| CERT-6 | Mid-Air M2 Motor Loss 3-Motor Recovery | `detect=77ms (M2), max_tilt=36.9 deg, landed=YES (vz=0.33 m/s)` | detect < 250ms, max_tilt < 48 deg, upright landing vz < 2.2 m/s | **PASS** |
