# Learned driver vs scripted autonomy

Seeds 0..3 (3), level 0, time limit 600 s per mission. Same scenario per seed for both drivers.

| mission | driver | success | mean time (s) | mean energy (kWh) | min tip margin | faults |
|---|---|---|---|---|---|---|
| M1 | scripted | 3/3 | 291 | 0.18 | 0.48 | 0 |
| M1 | learned | 3/3 | 292 | 0.18 | 0.48 | 0 |

Smoke run: BC policy from 4 expert seeds + 2 DAgger rounds (local, 30 epochs, level 0), M1 only. The real Colab-trained result replaces this file.
