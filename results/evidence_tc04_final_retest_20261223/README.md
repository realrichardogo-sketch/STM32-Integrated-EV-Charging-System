# TC04 final retest - post-test diagnostic captures

Two read-outs of the same G474 session after run `results/hw_20261223_142925` (TC04 final live
retest, overall FAIL on steady voltage 2075 mV). Both were taken with the 12 V supply switched off
(VIN = 0, VIN_UV condition present 0x100); the G474 stayed powered. They differ only in capture time.

| File | G474 time at STATUS | Origin |
|---|---|---|
| `TC04_Retest_Diagnostic_Log_t500982.txt` | t_ms = 500982 | owner capture, presentation copy `Results_And_Demo/04_Field_Diagnostics/` |
| `TC04_Retest_Diagnostic_Log_t576032.txt` | t_ms = 576032 | owner capture, identical to `Demo_and_Results/06_Communication_Timeout/TC04_Retest_Diagnostic_Log.txt` |

Archived 2026-12-23 unchanged (byte copies); hashes in `SHA256SUMS.txt`.
