# S8 Task 8a: the rig's placement study (R26)

Written by `tool/plane/rig_placement_study.py`; the record `asset/aero/rig_placement_study.json`. The rules and the grid are the module docstring's; the numbers below are the record's.

The thrower's base scanned over x 0.70-1.80, y 0.20-0.95 m (steps of 0.05), blocks [0.0, 0.05, 0.1] m, facings +y, -y, +x, -x; the pair 0.5334 m apart, both orders. 1200 candidates, 258 within the shoulder's reach 0.64 m, 12 from which all three throws solve at some facing, 70 pairings, 0 meeting every rule. 4909 s on the CPU.

**No placement meets every rule.** The nearest miss and the smallest change that would make it follow the tables.

## The thrower's candidates within reach

| base x, y, z (m) | facing (yaw) | h093: margin, axis until/after t_r, hand after, dryer, elbow | h097 | h100 | all three |
| --- | --- | --- | --- | --- | --- |
| 1.25, 0.80, 0.40 | +y (90) | the hold out of reach (63.9 mm) | the hold out of reach (64.0 mm) | the hold out of reach (59.2 mm) | no |
| 1.25, 0.80, 0.40 | -y (-90) | the hold out of reach (63.9 mm) | the hold out of reach (64.0 mm) | the hold out of reach (59.2 mm) | no |
| 1.25, 0.80, 0.40 | +x (0) | the hold out of reach (63.9 mm) | the hold out of reach (64.0 mm) | the hold out of reach (59.2 mm) | no |
| 1.25, 0.80, 0.40 | -x (180) | the hold out of reach (63.9 mm) | the hold out of reach (64.0 mm) | the hold out of reach (59.2 mm) | no |
| 1.30, 0.60, 0.40 | +y (90) | the hold out of reach (24.0 mm) | the hold out of reach (19.7 mm) | the hold out of reach (16.3 mm) | no |
| 1.30, 0.60, 0.40 | -y (-90) | the hold out of reach (24.0 mm) | the hold out of reach (19.7 mm) | the hold out of reach (16.3 mm) | no |
| 1.30, 0.60, 0.40 | +x (0) | the hold out of reach (24.0 mm) | the hold out of reach (19.7 mm) | the hold out of reach (16.3 mm) | no |
| 1.30, 0.60, 0.40 | -x (180) | the hold out of reach (24.0 mm) | the hold out of reach (19.7 mm) | the hold out of reach (16.3 mm) | no |
| 1.30, 0.65, 0.40 | +y (90) | the hold out of reach (35.8 mm) | the hold out of reach (32.3 mm) | the hold out of reach (29.3 mm) | no |
| 1.30, 0.65, 0.40 | -y (-90) | the hold out of reach (35.8 mm) | the hold out of reach (32.3 mm) | the hold out of reach (29.3 mm) | no |
| 1.30, 0.65, 0.40 | +x (0) | the hold out of reach (35.8 mm) | the hold out of reach (32.3 mm) | the hold out of reach (29.3 mm) | no |
| 1.30, 0.65, 0.40 | -x (180) | the hold out of reach (35.8 mm) | the hold out of reach (32.3 mm) | the hold out of reach (29.3 mm) | no |
| 1.30, 0.70, 0.40 | +y (90) | the hold out of reach (44.7 mm) | the hold out of reach (42.0 mm) | the hold out of reach (39.7 mm) | no |
| 1.30, 0.70, 0.40 | -y (-90) | the hold out of reach (44.7 mm) | the hold out of reach (42.0 mm) | the hold out of reach (39.7 mm) | no |
| 1.30, 0.70, 0.40 | +x (0) | the hold out of reach (44.7 mm) | the hold out of reach (42.0 mm) | the hold out of reach (39.7 mm) | no |
| 1.30, 0.70, 0.40 | -x (180) | the hold out of reach (44.7 mm) | the hold out of reach (42.0 mm) | the hold out of reach (39.7 mm) | no |
| 1.30, 0.75, 0.40 | +y (90) | the hold out of reach (50.7 mm) | the hold out of reach (49.3 mm) | the hold out of reach (48.5 mm) | no |
| 1.30, 0.75, 0.40 | -y (-90) | the hold out of reach (50.7 mm) | the hold out of reach (49.3 mm) | the hold out of reach (48.5 mm) | no |
| 1.30, 0.75, 0.40 | +x (0) | the hold out of reach (50.7 mm) | the hold out of reach (49.3 mm) | the hold out of reach (48.5 mm) | no |
| 1.30, 0.75, 0.40 | -x (180) | the hold out of reach (50.7 mm) | the hold out of reach (49.3 mm) | the hold out of reach (48.5 mm) | no |
| 1.30, 0.80, 0.40 | +y (90) | the hold out of reach (55.1 mm) | the hold out of reach (53.4 mm) | the hold out of reach (37.0 mm) | no |
| 1.30, 0.80, 0.40 | -y (-90) | the hold out of reach (55.1 mm) | the hold out of reach (53.4 mm) | the hold out of reach (37.0 mm) | no |
| 1.30, 0.80, 0.40 | +x (0) | the hold out of reach (55.1 mm) | the hold out of reach (53.4 mm) | the hold out of reach (37.0 mm) | no |
| 1.30, 0.80, 0.40 | -x (180) | the hold out of reach (55.1 mm) | the hold out of reach (53.4 mm) | the hold out of reach (37.0 mm) | no |
| 1.30, 0.85, 0.40 | +y (90) | the hold out of reach (55.1 mm) | the hold out of reach (39.2 mm) | the hold out of reach (34.0 mm) | no |
| 1.30, 0.85, 0.40 | -y (-90) | the hold out of reach (55.1 mm) | the hold out of reach (39.2 mm) | the hold out of reach (34.0 mm) | no |
| 1.30, 0.85, 0.40 | +x (0) | the hold out of reach (55.1 mm) | the hold out of reach (39.2 mm) | the hold out of reach (34.0 mm) | no |
| 1.30, 0.85, 0.40 | -x (180) | the hold out of reach (55.1 mm) | the hold out of reach (39.2 mm) | the hold out of reach (34.0 mm) | no |
| 1.30, 0.90, 0.40 | +y (90) | the hold out of reach (42.7 mm) | the hold out of reach (42.6 mm) | the hold out of reach (50.5 mm) | no |
| 1.30, 0.90, 0.40 | -y (-90) | the hold out of reach (42.7 mm) | the hold out of reach (42.6 mm) | the hold out of reach (50.5 mm) | no |
| 1.30, 0.90, 0.40 | +x (0) | the hold out of reach (42.7 mm) | the hold out of reach (42.6 mm) | the hold out of reach (50.5 mm) | no |
| 1.30, 0.90, 0.40 | -x (180) | the hold out of reach (42.7 mm) | the hold out of reach (42.6 mm) | the hold out of reach (50.5 mm) | no |
| 1.30, 0.95, 0.40 | +y (90) | the hold out of reach (52.6 mm) | the hold out of reach (64.8 mm) | the hold out of reach (76.0 mm) | no |
| 1.30, 0.95, 0.40 | -y (-90) | the hold out of reach (52.6 mm) | the hold out of reach (64.8 mm) | the hold out of reach (76.0 mm) | no |
| 1.30, 0.95, 0.40 | +x (0) | the hold out of reach (52.6 mm) | the hold out of reach (64.8 mm) | the hold out of reach (76.0 mm) | no |
| 1.30, 0.95, 0.40 | -x (180) | the hold out of reach (52.6 mm) | the hold out of reach (64.8 mm) | the hold out of reach (76.0 mm) | no |
| 1.35, 0.50, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 11.12 mm), 0.300/0.230, 0.065, 0.454, 0.022 FAILS reach+margin | 1.1 deg (arm4) (wrist 8.72 mm), 0.289/0.211, 0.055, 0.449, -0.020 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 24.28 mm), 0.283/0.211, 0.058, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.40 | -y (-90) | -88.4 deg (arm1) (wrist 11.12 mm), 0.300/0.230, 0.065, 0.454, 0.022 FAILS reach+margin | -88.4 deg (arm1) (wrist 8.72 mm), 0.289/0.211, 0.055, 0.449, -0.020 FAILS reach+margin+elbow | -88.4 deg (arm1) (wrist 24.28 mm), 0.283/0.211, 0.058, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.40 | +x (0) | 1.1 deg (arm4) (wrist 11.12 mm), 0.300/0.230, 0.065, 0.454, 0.022 FAILS reach+margin | 1.1 deg (arm4) (wrist 8.72 mm), 0.289/0.211, 0.055, 0.449, -0.020 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 24.28 mm), 0.283/0.211, 0.058, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 11.12 mm), 0.300/0.230, 0.065, 0.454, 0.022 FAILS reach+margin | 1.1 deg (arm4) (wrist 8.72 mm), 0.289/0.211, 0.055, 0.449, -0.020 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 24.28 mm), 0.283/0.211, 0.058, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.55, 0.40 | +y (90) | the hold out of reach (8.0 mm) | the hold out of reach (3.0 mm) | 1.1 deg (arm4) (wrist 11.62 mm), 0.283/0.201, 0.047, 0.441, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.55, 0.40 | -y (-90) | the hold out of reach (8.0 mm) | the hold out of reach (3.0 mm) | -97.2 deg (arm1) (wrist 11.62 mm), 0.283/0.201, 0.047, 0.441, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.55, 0.40 | +x (0) | the hold out of reach (8.0 mm) | the hold out of reach (3.0 mm) | -7.2 deg (arm1) (wrist 11.62 mm), 0.283/0.201, 0.047, 0.441, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.55, 0.40 | -x (180) | the hold out of reach (8.0 mm) | the hold out of reach (3.0 mm) | -2.1 deg (arm1) (wrist 11.62 mm), 0.283/0.201, 0.047, 0.441, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.60, 0.40 | +y (90) | the hold out of reach (19.0 mm) | the hold out of reach (14.7 mm) | the hold out of reach (11.3 mm) | no |
| 1.35, 0.60, 0.40 | -y (-90) | the hold out of reach (19.0 mm) | the hold out of reach (14.7 mm) | the hold out of reach (11.3 mm) | no |
| 1.35, 0.60, 0.40 | +x (0) | the hold out of reach (19.0 mm) | the hold out of reach (14.7 mm) | the hold out of reach (11.3 mm) | no |
| 1.35, 0.60, 0.40 | -x (180) | the hold out of reach (19.0 mm) | the hold out of reach (14.7 mm) | the hold out of reach (11.3 mm) | no |
| 1.35, 0.65, 0.40 | +y (90) | the hold out of reach (28.7 mm) | the hold out of reach (25.1 mm) | the hold out of reach (22.2 mm) | no |
| 1.35, 0.65, 0.40 | -y (-90) | the hold out of reach (28.7 mm) | the hold out of reach (25.1 mm) | the hold out of reach (22.2 mm) | no |
| 1.35, 0.65, 0.40 | +x (0) | the hold out of reach (28.7 mm) | the hold out of reach (25.1 mm) | the hold out of reach (22.2 mm) | no |
| 1.35, 0.65, 0.40 | -x (180) | the hold out of reach (28.7 mm) | the hold out of reach (25.1 mm) | the hold out of reach (22.2 mm) | no |
| 1.35, 0.70, 0.40 | +y (90) | the hold out of reach (36.5 mm) | the hold out of reach (33.9 mm) | the hold out of reach (32.0 mm) | no |
| 1.35, 0.70, 0.40 | -y (-90) | the hold out of reach (36.5 mm) | the hold out of reach (33.9 mm) | the hold out of reach (32.0 mm) | no |
| 1.35, 0.70, 0.40 | +x (0) | the hold out of reach (36.5 mm) | the hold out of reach (33.9 mm) | the hold out of reach (32.0 mm) | no |
| 1.35, 0.70, 0.40 | -x (180) | the hold out of reach (36.5 mm) | the hold out of reach (33.9 mm) | the hold out of reach (32.0 mm) | no |
| 1.35, 0.75, 0.40 | +y (90) | the hold out of reach (42.9 mm) | the hold out of reach (42.5 mm) | the hold out of reach (24.6 mm) | no |
| 1.35, 0.75, 0.40 | -y (-90) | the hold out of reach (42.9 mm) | the hold out of reach (42.5 mm) | the hold out of reach (24.6 mm) | no |
| 1.35, 0.75, 0.40 | +x (0) | the hold out of reach (42.9 mm) | the hold out of reach (42.5 mm) | the hold out of reach (24.6 mm) | no |
| 1.35, 0.75, 0.40 | -x (180) | the hold out of reach (42.9 mm) | the hold out of reach (42.5 mm) | the hold out of reach (24.6 mm) | no |
| 1.35, 0.80, 0.40 | +y (90) | the hold out of reach (47.4 mm) | the hold out of reach (29.1 mm) | the hold out of reach (23.2 mm) | no |
| 1.35, 0.80, 0.40 | -y (-90) | the hold out of reach (47.4 mm) | the hold out of reach (29.1 mm) | the hold out of reach (23.2 mm) | no |
| 1.35, 0.80, 0.40 | +x (0) | the hold out of reach (47.4 mm) | the hold out of reach (29.1 mm) | the hold out of reach (23.2 mm) | no |
| 1.35, 0.80, 0.40 | -x (180) | the hold out of reach (47.4 mm) | the hold out of reach (29.1 mm) | the hold out of reach (23.2 mm) | no |
| 1.35, 0.85, 0.40 | +y (90) | the hold out of reach (34.2 mm) | the hold out of reach (32.2 mm) | the hold out of reach (40.9 mm) | no |
| 1.35, 0.85, 0.40 | -y (-90) | the hold out of reach (34.2 mm) | the hold out of reach (32.2 mm) | the hold out of reach (40.9 mm) | no |
| 1.35, 0.85, 0.40 | +x (0) | the hold out of reach (34.2 mm) | the hold out of reach (32.2 mm) | the hold out of reach (40.9 mm) | no |
| 1.35, 0.85, 0.40 | -x (180) | the hold out of reach (34.2 mm) | the hold out of reach (32.2 mm) | the hold out of reach (40.9 mm) | no |
| 1.35, 0.90, 0.40 | +y (90) | the hold out of reach (41.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (65.0 mm) | no |
| 1.35, 0.90, 0.40 | -y (-90) | the hold out of reach (41.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (65.0 mm) | no |
| 1.35, 0.90, 0.40 | +x (0) | the hold out of reach (41.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (65.0 mm) | no |
| 1.35, 0.90, 0.40 | -x (180) | the hold out of reach (41.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (65.0 mm) | no |
| 1.35, 0.95, 0.40 | +y (90) | the hold out of reach (62.8 mm) | the hold out of reach (74.9 mm) | the hold out of reach (86.7 mm) | no |
| 1.35, 0.95, 0.40 | -y (-90) | the hold out of reach (62.8 mm) | the hold out of reach (74.9 mm) | the hold out of reach (86.7 mm) | no |
| 1.35, 0.95, 0.40 | +x (0) | the hold out of reach (62.8 mm) | the hold out of reach (74.9 mm) | the hold out of reach (86.7 mm) | no |
| 1.35, 0.95, 0.40 | -x (180) | the hold out of reach (62.8 mm) | the hold out of reach (74.9 mm) | the hold out of reach (86.7 mm) | no |
| 1.40, 0.45, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 0.94 mm), 0.300/0.230, 0.065, 0.454, 0.059 FAILS reach+margin | 8.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.013 FAILS margin | 13.8 deg (arm3) (wrist 15.71 mm), 0.284/0.209, 0.054, 0.445, -0.012 FAILS reach+elbow | no |
| 1.40, 0.45, 0.40 | -y (-90) | -81.0 deg (arm1) (wrist 0.94 mm), 0.300/0.230, 0.065, 0.454, 0.059 FAILS reach+margin | -81.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.013 FAILS margin | -81.0 deg (arm1) (wrist 15.71 mm), 0.284/0.209, 0.054, 0.445, -0.012 FAILS reach+margin+elbow | no |
| 1.40, 0.45, 0.40 | +x (0) | 1.1 deg (arm4) (wrist 0.94 mm), 0.300/0.230, 0.065, 0.454, 0.059 FAILS reach+margin | 8.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.013 FAILS margin | 9.0 deg (arm1) (wrist 15.71 mm), 0.284/0.209, 0.054, 0.445, -0.012 FAILS reach+margin+elbow | no |
| 1.40, 0.45, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 0.94 mm), 0.300/0.230, 0.065, 0.454, 0.059 FAILS reach+margin | 8.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.013 FAILS margin | 9.7 deg (arm1) (wrist 15.71 mm), 0.284/0.209, 0.054, 0.445, -0.012 FAILS reach+margin+elbow | no |
| 1.40, 0.50, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 9.17 mm), 0.300/0.230, 0.065, 0.454, 0.091 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.56 mm), 0.289/0.211, 0.052, 0.449, 0.071 FAILS reach+margin | 2.1 deg (arm4), 0.284/0.200, 0.047, 0.445, 0.038 FAILS margin | no |
| 1.40, 0.50, 0.40 | -y (-90) | -88.6 deg (arm1) (wrist 9.17 mm), 0.300/0.230, 0.065, 0.454, 0.091 FAILS reach+margin | -88.6 deg (arm1) (wrist 3.56 mm), 0.289/0.211, 0.052, 0.449, 0.071 FAILS reach+margin | -88.6 deg (arm1), 0.284/0.200, 0.047, 0.445, 0.038 FAILS margin | no |
| 1.40, 0.50, 0.40 | +x (0) | 1.1 deg (arm4) (wrist 9.17 mm), 0.300/0.230, 0.065, 0.454, 0.091 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.56 mm), 0.289/0.211, 0.052, 0.449, 0.071 FAILS reach+margin | 1.4 deg (arm1), 0.284/0.200, 0.047, 0.445, 0.038 FAILS margin | no |
| 1.40, 0.50, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 9.17 mm), 0.300/0.230, 0.065, 0.454, 0.091 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.56 mm), 0.289/0.211, 0.052, 0.449, 0.071 FAILS reach+margin | 2.1 deg (arm4), 0.284/0.200, 0.047, 0.445, 0.038 FAILS margin | no |
| 1.40, 0.55, 0.40 | +y (90) | the hold out of reach (5.2 mm) | the hold out of reach (0.2 mm) | 1.1 deg (arm4) (wrist 8.82 mm), 0.284/0.200, 0.047, 0.444, 0.072 FAILS reach+margin | no |
| 1.40, 0.55, 0.40 | -y (-90) | the hold out of reach (5.2 mm) | the hold out of reach (0.2 mm) | -96.2 deg (arm1) (wrist 8.82 mm), 0.284/0.200, 0.047, 0.444, 0.072 FAILS reach+margin | no |
| 1.40, 0.55, 0.40 | +x (0) | the hold out of reach (5.2 mm) | the hold out of reach (0.2 mm) | -6.2 deg (arm1) (wrist 8.82 mm), 0.284/0.200, 0.047, 0.444, 0.072 FAILS reach+margin | no |
| 1.40, 0.55, 0.40 | -x (180) | the hold out of reach (5.2 mm) | the hold out of reach (0.2 mm) | 0.5 deg (arm1) (wrist 8.82 mm), 0.284/0.200, 0.047, 0.444, 0.072 FAILS reach+margin | no |
| 1.40, 0.60, 0.40 | +y (90) | the hold out of reach (14.5 mm) | the hold out of reach (10.1 mm) | the hold out of reach (6.4 mm) | no |
| 1.40, 0.60, 0.40 | -y (-90) | the hold out of reach (14.5 mm) | the hold out of reach (10.1 mm) | the hold out of reach (6.4 mm) | no |
| 1.40, 0.60, 0.40 | +x (0) | the hold out of reach (14.5 mm) | the hold out of reach (10.1 mm) | the hold out of reach (6.4 mm) | no |
| 1.40, 0.60, 0.40 | -x (180) | the hold out of reach (14.5 mm) | the hold out of reach (10.1 mm) | the hold out of reach (6.4 mm) | no |
| 1.40, 0.65, 0.40 | +y (90) | the hold out of reach (22.9 mm) | the hold out of reach (19.3 mm) | the hold out of reach (16.4 mm) | no |
| 1.40, 0.65, 0.40 | -y (-90) | the hold out of reach (22.9 mm) | the hold out of reach (19.3 mm) | the hold out of reach (16.4 mm) | no |
| 1.40, 0.65, 0.40 | +x (0) | the hold out of reach (22.9 mm) | the hold out of reach (19.3 mm) | the hold out of reach (16.4 mm) | no |
| 1.40, 0.65, 0.40 | -x (180) | the hold out of reach (22.9 mm) | the hold out of reach (19.3 mm) | the hold out of reach (16.4 mm) | no |
| 1.40, 0.70, 0.40 | +y (90) | the hold out of reach (30.4 mm) | the hold out of reach (29.7 mm) | the hold out of reach (6.7 mm) | no |
| 1.40, 0.70, 0.40 | -y (-90) | the hold out of reach (30.4 mm) | the hold out of reach (29.7 mm) | the hold out of reach (6.7 mm) | no |
| 1.40, 0.70, 0.40 | +x (0) | the hold out of reach (30.4 mm) | the hold out of reach (29.7 mm) | the hold out of reach (6.7 mm) | no |
| 1.40, 0.70, 0.40 | -x (180) | the hold out of reach (30.4 mm) | the hold out of reach (29.7 mm) | the hold out of reach (6.7 mm) | no |
| 1.40, 0.75, 0.40 | +y (90) | the hold out of reach (32.9 mm) | the hold out of reach (15.1 mm) | the hold out of reach (18.2 mm) | no |
| 1.40, 0.75, 0.40 | -y (-90) | the hold out of reach (32.9 mm) | the hold out of reach (15.1 mm) | the hold out of reach (18.2 mm) | no |
| 1.40, 0.75, 0.40 | +x (0) | the hold out of reach (32.9 mm) | the hold out of reach (15.1 mm) | the hold out of reach (18.2 mm) | no |
| 1.40, 0.75, 0.40 | -x (180) | the hold out of reach (32.9 mm) | the hold out of reach (15.1 mm) | the hold out of reach (18.2 mm) | no |
| 1.40, 0.80, 0.40 | +y (90) | the hold out of reach (23.1 mm) | the hold out of reach (26.1 mm) | the hold out of reach (37.6 mm) | no |
| 1.40, 0.80, 0.40 | -y (-90) | the hold out of reach (23.1 mm) | the hold out of reach (26.1 mm) | the hold out of reach (37.6 mm) | no |
| 1.40, 0.80, 0.40 | +x (0) | the hold out of reach (23.1 mm) | the hold out of reach (26.1 mm) | the hold out of reach (37.6 mm) | no |
| 1.40, 0.80, 0.40 | -x (180) | the hold out of reach (23.1 mm) | the hold out of reach (26.1 mm) | the hold out of reach (37.6 mm) | no |
| 1.40, 0.85, 0.40 | +y (90) | the hold out of reach (34.2 mm) | the hold out of reach (46.9 mm) | the hold out of reach (55.7 mm) | no |
| 1.40, 0.85, 0.40 | -y (-90) | the hold out of reach (34.2 mm) | the hold out of reach (46.9 mm) | the hold out of reach (55.7 mm) | no |
| 1.40, 0.85, 0.40 | +x (0) | the hold out of reach (34.2 mm) | the hold out of reach (46.9 mm) | the hold out of reach (55.7 mm) | no |
| 1.40, 0.85, 0.40 | -x (180) | the hold out of reach (34.2 mm) | the hold out of reach (46.9 mm) | the hold out of reach (55.7 mm) | no |
| 1.40, 0.90, 0.40 | +y (90) | the hold out of reach (53.4 mm) | the hold out of reach (66.1 mm) | the hold out of reach (78.5 mm) | no |
| 1.40, 0.90, 0.40 | -y (-90) | the hold out of reach (53.4 mm) | the hold out of reach (66.1 mm) | the hold out of reach (78.5 mm) | no |
| 1.40, 0.90, 0.40 | +x (0) | the hold out of reach (53.4 mm) | the hold out of reach (66.1 mm) | the hold out of reach (78.5 mm) | no |
| 1.40, 0.90, 0.40 | -x (180) | the hold out of reach (53.4 mm) | the hold out of reach (66.1 mm) | the hold out of reach (78.5 mm) | no |
| 1.45, 0.40, 0.40 | +y (90) | 12.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 20.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.017 | 13.8 deg (arm3) (wrist 16.45 mm), 0.283/0.213, 0.054, 0.445, -0.005 FAILS reach+elbow | no |
| 1.45, 0.40, 0.40 | -y (-90) | -75.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | -75.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.017 FAILS margin | -75.5 deg (arm1) (wrist 16.45 mm), 0.283/0.213, 0.054, 0.445, -0.005 FAILS reach+margin+elbow | no |
| 1.45, 0.40, 0.40 | +x (0) | 12.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 14.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.017 | 13.8 deg (arm3) (wrist 16.45 mm), 0.283/0.213, 0.054, 0.445, -0.005 FAILS reach+elbow | no |
| 1.45, 0.40, 0.40 | -x (180) | 12.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 17.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.017 | 13.8 deg (arm3) (wrist 16.45 mm), 0.283/0.213, 0.054, 0.445, -0.005 FAILS reach+elbow | no |
| 1.45, 0.45, 0.40 | +y (90) | 3.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.106 FAILS margin | 11.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.085 | 17.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.055 | no |
| 1.45, 0.45, 0.40 | -y (-90) | -82.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.106 FAILS margin | -82.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.085 FAILS margin | -82.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 FAILS margin | no |
| 1.45, 0.45, 0.40 | +x (0) | 3.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.106 FAILS margin | 8.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.085 FAILS margin | 8.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 FAILS margin | no |
| 1.45, 0.45, 0.40 | -x (180) | 3.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.106 FAILS margin | 11.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.085 | 13.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 | no |
| 1.45, 0.50, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 6.18 mm), 0.300/0.230, 0.065, 0.454, 0.129 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.90 mm), 0.289/0.211, 0.052, 0.449, 0.114 FAILS reach+margin | 5.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.094 FAILS margin | no |
| 1.45, 0.50, 0.40 | -y (-90) | -88.8 deg (arm1) (wrist 6.18 mm), 0.300/0.230, 0.065, 0.454, 0.129 FAILS reach+margin | -88.8 deg (arm1) (wrist 0.90 mm), 0.289/0.211, 0.052, 0.449, 0.114 FAILS reach+margin | -88.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.094 FAILS margin | no |
| 1.45, 0.50, 0.40 | +x (0) | 1.1 deg (arm4) (wrist 6.18 mm), 0.300/0.230, 0.065, 0.454, 0.129 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.90 mm), 0.289/0.211, 0.052, 0.449, 0.114 FAILS reach+margin | 1.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.094 FAILS margin | no |
| 1.45, 0.50, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 6.18 mm), 0.300/0.230, 0.065, 0.454, 0.129 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.90 mm), 0.289/0.211, 0.052, 0.449, 0.114 FAILS reach+margin | 5.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.094 FAILS margin | no |
| 1.45, 0.55, 0.40 | +y (90) | the hold out of reach (1.6 mm) | 1.1 deg (arm4) (wrist 8.84 mm), 0.289/0.211, 0.052, 0.449, 0.098 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.33 mm), 0.283/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.45, 0.55, 0.40 | -y (-90) | the hold out of reach (1.6 mm) | -95.5 deg (arm1) (wrist 8.84 mm), 0.289/0.211, 0.052, 0.449, 0.098 FAILS reach+margin | -95.5 deg (arm1) (wrist 5.33 mm), 0.283/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.45, 0.55, 0.40 | +x (0) | the hold out of reach (1.6 mm) | -5.5 deg (arm1) (wrist 8.84 mm), 0.289/0.211, 0.052, 0.449, 0.098 FAILS reach+margin | -5.5 deg (arm1) (wrist 5.33 mm), 0.283/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.45, 0.55, 0.40 | -x (180) | the hold out of reach (1.6 mm) | 1.1 deg (arm4) (wrist 8.84 mm), 0.289/0.211, 0.052, 0.449, 0.098 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.33 mm), 0.283/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.45, 0.60, 0.40 | +y (90) | the hold out of reach (10.0 mm) | the hold out of reach (4.7 mm) | 1.1 deg (arm4) (wrist 13.19 mm), 0.284/0.200, 0.045, 0.436, 0.045 FAILS reach+margin | no |
| 1.45, 0.60, 0.40 | -y (-90) | the hold out of reach (10.0 mm) | the hold out of reach (4.7 mm) | -102.1 deg (arm1) (wrist 13.19 mm), 0.284/0.200, 0.045, 0.436, 0.045 FAILS reach+margin | no |
| 1.45, 0.60, 0.40 | +x (0) | the hold out of reach (10.0 mm) | the hold out of reach (4.7 mm) | -12.1 deg (arm1) (wrist 13.19 mm), 0.284/0.200, 0.045, 0.436, 0.045 FAILS reach+margin | no |
| 1.45, 0.60, 0.40 | -x (180) | the hold out of reach (10.0 mm) | the hold out of reach (4.7 mm) | -1.8 deg (arm1) (wrist 13.19 mm), 0.284/0.200, 0.045, 0.436, 0.045 FAILS reach+margin | no |
| 1.45, 0.65, 0.40 | +y (90) | the hold out of reach (18.2 mm) | the hold out of reach (3.2 mm) | the hold out of reach (2.7 mm) | no |
| 1.45, 0.65, 0.40 | -y (-90) | the hold out of reach (18.2 mm) | the hold out of reach (3.2 mm) | the hold out of reach (2.7 mm) | no |
| 1.45, 0.65, 0.40 | +x (0) | the hold out of reach (18.2 mm) | the hold out of reach (3.2 mm) | the hold out of reach (2.7 mm) | no |
| 1.45, 0.65, 0.40 | -x (180) | the hold out of reach (18.2 mm) | the hold out of reach (3.2 mm) | the hold out of reach (2.7 mm) | no |
| 1.45, 0.70, 0.40 | +y (90) | the hold out of reach (11.3 mm) | the hold out of reach (10.5 mm) | the hold out of reach (19.1 mm) | no |
| 1.45, 0.70, 0.40 | -y (-90) | the hold out of reach (11.3 mm) | the hold out of reach (10.5 mm) | the hold out of reach (19.1 mm) | no |
| 1.45, 0.70, 0.40 | +x (0) | the hold out of reach (11.3 mm) | the hold out of reach (10.5 mm) | the hold out of reach (19.1 mm) | no |
| 1.45, 0.70, 0.40 | -x (180) | the hold out of reach (11.3 mm) | the hold out of reach (10.5 mm) | the hold out of reach (19.1 mm) | no |
| 1.45, 0.75, 0.40 | +y (90) | the hold out of reach (15.4 mm) | the hold out of reach (26.7 mm) | the hold out of reach (37.3 mm) | no |
| 1.45, 0.75, 0.40 | -y (-90) | the hold out of reach (15.4 mm) | the hold out of reach (26.7 mm) | the hold out of reach (37.3 mm) | no |
| 1.45, 0.75, 0.40 | +x (0) | the hold out of reach (15.4 mm) | the hold out of reach (26.7 mm) | the hold out of reach (37.3 mm) | no |
| 1.45, 0.75, 0.40 | -x (180) | the hold out of reach (15.4 mm) | the hold out of reach (26.7 mm) | the hold out of reach (37.3 mm) | no |
| 1.45, 0.80, 0.40 | +y (90) | the hold out of reach (30.2 mm) | the hold out of reach (40.3 mm) | the hold out of reach (53.0 mm) | no |
| 1.45, 0.80, 0.40 | -y (-90) | the hold out of reach (30.2 mm) | the hold out of reach (40.3 mm) | the hold out of reach (53.0 mm) | no |
| 1.45, 0.80, 0.40 | +x (0) | the hold out of reach (30.2 mm) | the hold out of reach (40.3 mm) | the hold out of reach (53.0 mm) | no |
| 1.45, 0.80, 0.40 | -x (180) | the hold out of reach (30.2 mm) | the hold out of reach (40.3 mm) | the hold out of reach (53.0 mm) | no |
| 1.45, 0.85, 0.40 | +y (90) | the hold out of reach (47.7 mm) | the hold out of reach (62.8 mm) | the hold out of reach (76.5 mm) | no |
| 1.45, 0.85, 0.40 | -y (-90) | the hold out of reach (47.7 mm) | the hold out of reach (62.8 mm) | the hold out of reach (76.5 mm) | no |
| 1.45, 0.85, 0.40 | +x (0) | the hold out of reach (47.7 mm) | the hold out of reach (62.8 mm) | the hold out of reach (76.5 mm) | no |
| 1.45, 0.85, 0.40 | -x (180) | the hold out of reach (47.7 mm) | the hold out of reach (62.8 mm) | the hold out of reach (76.5 mm) | no |
| 1.50, 0.40, 0.40 | +y (90) | 17.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 | 25.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 26.5 deg (arm3), 0.283/0.200, 0.047, 0.445, 0.035 | yes |
| 1.50, 0.40, 0.40 | -y (-90) | -77.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | -77.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | -77.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.035 FAILS margin | no |
| 1.50, 0.40, 0.40 | +x (0) | 13.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.098 | 13.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 | 13.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.035 | yes |
| 1.50, 0.40, 0.40 | -x (180) | 17.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 | 21.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 | 21.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.035 | yes |
| 1.50, 0.45, 0.40 | +y (90) | 8.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | 16.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.078 | 22.6 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.50, 0.45, 0.40 | -y (-90) | -82.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | -82.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.078 FAILS margin | -82.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.45, 0.40 | +x (0) | 7.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | 7.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.078 FAILS margin | 7.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.45, 0.40 | -x (180) | 8.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | 16.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.078 | 17.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.50, 0.50, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 1.76 mm), 0.300/0.230, 0.065, 0.454, 0.090 FAILS reach+margin | 6.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.069 FAILS margin | 12.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.044 | no |
| 1.50, 0.50, 0.40 | -y (-90) | -88.9 deg (arm1) (wrist 1.76 mm), 0.300/0.230, 0.065, 0.454, 0.090 FAILS reach+margin | -88.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.069 FAILS margin | -88.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.50, 0.50, 0.40 | +x (0) | 1.1 deg (arm1) (wrist 1.76 mm), 0.300/0.230, 0.065, 0.454, 0.090 FAILS reach+margin | 1.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.069 FAILS margin | 1.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.50, 0.50, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 1.76 mm), 0.300/0.230, 0.065, 0.454, 0.090 FAILS reach+margin | 6.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.069 FAILS margin | 12.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.044 | no |
| 1.50, 0.55, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 8.92 mm), 0.300/0.230, 0.065, 0.454, 0.070 FAILS reach+margin | 1.1 deg (arm4) (wrist 4.11 mm), 0.289/0.211, 0.052, 0.449, 0.046 FAILS reach+margin | 1.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.010 FAILS margin | no |
| 1.50, 0.55, 0.40 | -y (-90) | -94.9 deg (arm1) (wrist 8.92 mm), 0.300/0.230, 0.065, 0.454, 0.070 FAILS reach+margin | -94.9 deg (arm1) (wrist 4.11 mm), 0.289/0.211, 0.052, 0.449, 0.046 FAILS reach+margin | -94.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.010 FAILS margin | no |
| 1.50, 0.55, 0.40 | +x (0) | -4.9 deg (arm1) (wrist 8.92 mm), 0.300/0.230, 0.065, 0.454, 0.070 FAILS reach+margin | -4.9 deg (arm1) (wrist 4.11 mm), 0.289/0.211, 0.052, 0.449, 0.046 FAILS reach+margin | -4.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.010 FAILS margin | no |
| 1.50, 0.55, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 8.92 mm), 0.300/0.230, 0.065, 0.454, 0.070 FAILS reach+margin | 1.1 deg (arm4) (wrist 4.11 mm), 0.289/0.211, 0.052, 0.449, 0.046 FAILS reach+margin | 1.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.010 FAILS margin | no |
| 1.50, 0.60, 0.40 | +y (90) | the hold out of reach (2.3 mm) | 1.1 deg (arm4) (wrist 11.60 mm), 0.289/0.211, 0.052, 0.447, -0.029 FAILS reach+margin+elbow | the hold out of reach (8.5 mm) | no |
| 1.50, 0.60, 0.40 | -y (-90) | the hold out of reach (2.3 mm) | -100.9 deg (arm1) (wrist 11.60 mm), 0.289/0.211, 0.052, 0.447, -0.029 FAILS reach+margin+elbow | the hold out of reach (8.5 mm) | no |
| 1.50, 0.60, 0.40 | +x (0) | the hold out of reach (2.3 mm) | -10.9 deg (arm1) (wrist 11.60 mm), 0.289/0.211, 0.052, 0.447, -0.029 FAILS reach+margin+elbow | the hold out of reach (8.5 mm) | no |
| 1.50, 0.60, 0.40 | -x (180) | the hold out of reach (2.3 mm) | 1.1 deg (arm4) (wrist 11.60 mm), 0.289/0.211, 0.052, 0.447, -0.029 FAILS reach+margin+elbow | the hold out of reach (8.5 mm) | no |
| 1.50, 0.65, 0.40 | +y (90) | the hold out of reach (5.1 mm) | the hold out of reach (13.7 mm) | the hold out of reach (22.0 mm) | no |
| 1.50, 0.65, 0.40 | -y (-90) | the hold out of reach (5.1 mm) | the hold out of reach (13.7 mm) | the hold out of reach (22.0 mm) | no |
| 1.50, 0.65, 0.40 | +x (0) | the hold out of reach (5.1 mm) | the hold out of reach (13.7 mm) | the hold out of reach (22.0 mm) | no |
| 1.50, 0.65, 0.40 | -x (180) | the hold out of reach (5.1 mm) | the hold out of reach (13.7 mm) | the hold out of reach (22.0 mm) | no |
| 1.50, 0.70, 0.40 | +y (90) | the hold out of reach (20.4 mm) | the hold out of reach (29.0 mm) | the hold out of reach (37.2 mm) | no |
| 1.50, 0.70, 0.40 | -y (-90) | the hold out of reach (20.4 mm) | the hold out of reach (29.0 mm) | the hold out of reach (37.2 mm) | no |
| 1.50, 0.70, 0.40 | +x (0) | the hold out of reach (20.4 mm) | the hold out of reach (29.0 mm) | the hold out of reach (37.2 mm) | no |
| 1.50, 0.70, 0.40 | -x (180) | the hold out of reach (20.4 mm) | the hold out of reach (29.0 mm) | the hold out of reach (37.2 mm) | no |
| 1.50, 0.75, 0.40 | +y (90) | the hold out of reach (37.2 mm) | the hold out of reach (45.8 mm) | the hold out of reach (54.1 mm) | no |
| 1.50, 0.75, 0.40 | -y (-90) | the hold out of reach (37.2 mm) | the hold out of reach (45.8 mm) | the hold out of reach (54.1 mm) | no |
| 1.50, 0.75, 0.40 | +x (0) | the hold out of reach (37.2 mm) | the hold out of reach (45.8 mm) | the hold out of reach (54.1 mm) | no |
| 1.50, 0.75, 0.40 | -x (180) | the hold out of reach (37.2 mm) | the hold out of reach (45.8 mm) | the hold out of reach (54.1 mm) | no |
| 1.55, 0.45, 0.40 | +y (90) | 17.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.026 | the hold out of reach (10.8 mm) | the hold out of reach (25.5 mm) | no |
| 1.55, 0.45, 0.40 | -y (-90) | -83.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.026 FAILS margin | the hold out of reach (10.8 mm) | the hold out of reach (25.5 mm) | no |
| 1.55, 0.45, 0.40 | +x (0) | 6.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.026 FAILS margin | the hold out of reach (10.8 mm) | the hold out of reach (25.5 mm) | no |
| 1.55, 0.45, 0.40 | -x (180) | 17.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.026 | the hold out of reach (10.8 mm) | the hold out of reach (25.5 mm) | no |
| 1.55, 0.50, 0.40 | +y (90) | 9.0 deg (arm4), 0.301/0.230, 0.065, 0.454, 0.012 FAILS margin | the hold out of reach (11.3 mm) | the hold out of reach (25.0 mm) | no |
| 1.55, 0.50, 0.40 | -y (-90) | -89.0 deg (arm1), 0.301/0.230, 0.065, 0.454, 0.012 FAILS margin | the hold out of reach (11.3 mm) | the hold out of reach (25.0 mm) | no |
| 1.55, 0.50, 0.40 | +x (0) | 1.0 deg (arm1), 0.301/0.230, 0.065, 0.454, 0.012 FAILS margin | the hold out of reach (11.3 mm) | the hold out of reach (25.0 mm) | no |
| 1.55, 0.50, 0.40 | -x (180) | 9.0 deg (arm4), 0.301/0.230, 0.065, 0.454, 0.012 FAILS margin | the hold out of reach (11.3 mm) | the hold out of reach (25.0 mm) | no |
| 1.55, 0.55, 0.40 | +y (90) | the hold out of reach (4.0 mm) | the hold out of reach (16.9 mm) | the hold out of reach (29.3 mm) | no |
| 1.55, 0.55, 0.40 | -y (-90) | the hold out of reach (4.0 mm) | the hold out of reach (16.9 mm) | the hold out of reach (29.3 mm) | no |
| 1.55, 0.55, 0.40 | +x (0) | the hold out of reach (4.0 mm) | the hold out of reach (16.9 mm) | the hold out of reach (29.3 mm) | no |
| 1.55, 0.55, 0.40 | -x (180) | the hold out of reach (4.0 mm) | the hold out of reach (16.9 mm) | the hold out of reach (29.3 mm) | no |
| 1.55, 0.60, 0.40 | +y (90) | the hold out of reach (14.2 mm) | the hold out of reach (26.0 mm) | the hold out of reach (37.5 mm) | no |
| 1.55, 0.60, 0.40 | -y (-90) | the hold out of reach (14.2 mm) | the hold out of reach (26.0 mm) | the hold out of reach (37.5 mm) | no |
| 1.55, 0.60, 0.40 | +x (0) | the hold out of reach (14.2 mm) | the hold out of reach (26.0 mm) | the hold out of reach (37.5 mm) | no |
| 1.55, 0.60, 0.40 | -x (180) | the hold out of reach (14.2 mm) | the hold out of reach (26.0 mm) | the hold out of reach (37.5 mm) | no |
| 1.25, 0.65, 0.45 | +y (90) | the hold out of reach (48.9 mm) | the hold out of reach (45.9 mm) | the hold out of reach (43.3 mm) | no |
| 1.25, 0.65, 0.45 | -y (-90) | the hold out of reach (48.9 mm) | the hold out of reach (45.9 mm) | the hold out of reach (43.3 mm) | no |
| 1.25, 0.65, 0.45 | +x (0) | the hold out of reach (48.9 mm) | the hold out of reach (45.9 mm) | the hold out of reach (43.3 mm) | no |
| 1.25, 0.65, 0.45 | -x (180) | the hold out of reach (48.9 mm) | the hold out of reach (45.9 mm) | the hold out of reach (43.3 mm) | no |
| 1.25, 0.70, 0.45 | +y (90) | the hold out of reach (57.4 mm) | the hold out of reach (55.9 mm) | the hold out of reach (54.1 mm) | no |
| 1.25, 0.70, 0.45 | -y (-90) | the hold out of reach (57.4 mm) | the hold out of reach (55.9 mm) | the hold out of reach (54.1 mm) | no |
| 1.25, 0.70, 0.45 | +x (0) | the hold out of reach (57.4 mm) | the hold out of reach (55.9 mm) | the hold out of reach (54.1 mm) | no |
| 1.25, 0.70, 0.45 | -x (180) | the hold out of reach (57.4 mm) | the hold out of reach (55.9 mm) | the hold out of reach (54.1 mm) | no |
| 1.25, 0.75, 0.45 | +y (90) | the hold out of reach (61.5 mm) | the hold out of reach (61.4 mm) | the hold out of reach (60.6 mm) | no |
| 1.25, 0.75, 0.45 | -y (-90) | the hold out of reach (61.5 mm) | the hold out of reach (61.4 mm) | the hold out of reach (60.6 mm) | no |
| 1.25, 0.75, 0.45 | +x (0) | the hold out of reach (61.5 mm) | the hold out of reach (61.4 mm) | the hold out of reach (60.6 mm) | no |
| 1.25, 0.75, 0.45 | -x (180) | the hold out of reach (61.5 mm) | the hold out of reach (61.4 mm) | the hold out of reach (60.6 mm) | no |
| 1.25, 0.80, 0.45 | +y (90) | the hold out of reach (62.7 mm) | the hold out of reach (63.8 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.80, 0.45 | -y (-90) | the hold out of reach (62.7 mm) | the hold out of reach (63.8 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.80, 0.45 | +x (0) | the hold out of reach (62.7 mm) | the hold out of reach (63.8 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.80, 0.45 | -x (180) | the hold out of reach (62.7 mm) | the hold out of reach (63.8 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.85, 0.45 | +y (90) | the hold out of reach (62.6 mm) | the hold out of reach (65.2 mm) | the hold out of reach (71.3 mm) | no |
| 1.25, 0.85, 0.45 | -y (-90) | the hold out of reach (62.6 mm) | the hold out of reach (65.2 mm) | the hold out of reach (71.3 mm) | no |
| 1.25, 0.85, 0.45 | +x (0) | the hold out of reach (62.6 mm) | the hold out of reach (65.2 mm) | the hold out of reach (71.3 mm) | no |
| 1.25, 0.85, 0.45 | -x (180) | the hold out of reach (62.6 mm) | the hold out of reach (65.2 mm) | the hold out of reach (71.3 mm) | no |
| 1.25, 0.90, 0.45 | +y (90) | the hold out of reach (64.3 mm) | the hold out of reach (61.2 mm) | the hold out of reach (51.3 mm) | no |
| 1.25, 0.90, 0.45 | -y (-90) | the hold out of reach (64.3 mm) | the hold out of reach (61.2 mm) | the hold out of reach (51.3 mm) | no |
| 1.25, 0.90, 0.45 | +x (0) | the hold out of reach (64.3 mm) | the hold out of reach (61.2 mm) | the hold out of reach (51.3 mm) | no |
| 1.25, 0.90, 0.45 | -x (180) | the hold out of reach (64.3 mm) | the hold out of reach (61.2 mm) | the hold out of reach (51.3 mm) | no |
| 1.25, 0.95, 0.45 | +y (90) | the hold out of reach (56.1 mm) | the hold out of reach (51.3 mm) | the hold out of reach (52.4 mm) | no |
| 1.25, 0.95, 0.45 | -y (-90) | the hold out of reach (56.1 mm) | the hold out of reach (51.3 mm) | the hold out of reach (52.4 mm) | no |
| 1.25, 0.95, 0.45 | +x (0) | the hold out of reach (56.1 mm) | the hold out of reach (51.3 mm) | the hold out of reach (52.4 mm) | no |
| 1.25, 0.95, 0.45 | -x (180) | the hold out of reach (56.1 mm) | the hold out of reach (51.3 mm) | the hold out of reach (52.4 mm) | no |
| 1.30, 0.55, 0.45 | +y (90) | the hold out of reach (16.6 mm) | the hold out of reach (11.5 mm) | the hold out of reach (7.7 mm) | no |
| 1.30, 0.55, 0.45 | -y (-90) | the hold out of reach (16.6 mm) | the hold out of reach (11.5 mm) | the hold out of reach (7.7 mm) | no |
| 1.30, 0.55, 0.45 | +x (0) | the hold out of reach (16.6 mm) | the hold out of reach (11.5 mm) | the hold out of reach (7.7 mm) | no |
| 1.30, 0.55, 0.45 | -x (180) | the hold out of reach (16.6 mm) | the hold out of reach (11.5 mm) | the hold out of reach (7.7 mm) | no |
| 1.30, 0.60, 0.45 | +y (90) | the hold out of reach (29.1 mm) | the hold out of reach (25.1 mm) | the hold out of reach (21.9 mm) | no |
| 1.30, 0.60, 0.45 | -y (-90) | the hold out of reach (29.1 mm) | the hold out of reach (25.1 mm) | the hold out of reach (21.9 mm) | no |
| 1.30, 0.60, 0.45 | +x (0) | the hold out of reach (29.1 mm) | the hold out of reach (25.1 mm) | the hold out of reach (21.9 mm) | no |
| 1.30, 0.60, 0.45 | -x (180) | the hold out of reach (29.1 mm) | the hold out of reach (25.1 mm) | the hold out of reach (21.9 mm) | no |
| 1.30, 0.65, 0.45 | +y (90) | the hold out of reach (39.5 mm) | the hold out of reach (36.6 mm) | the hold out of reach (34.1 mm) | no |
| 1.30, 0.65, 0.45 | -y (-90) | the hold out of reach (39.5 mm) | the hold out of reach (36.6 mm) | the hold out of reach (34.1 mm) | no |
| 1.30, 0.65, 0.45 | +x (0) | the hold out of reach (39.5 mm) | the hold out of reach (36.6 mm) | the hold out of reach (34.1 mm) | no |
| 1.30, 0.65, 0.45 | -x (180) | the hold out of reach (39.5 mm) | the hold out of reach (36.6 mm) | the hold out of reach (34.1 mm) | no |
| 1.30, 0.70, 0.45 | +y (90) | the hold out of reach (46.9 mm) | the hold out of reach (45.2 mm) | the hold out of reach (43.4 mm) | no |
| 1.30, 0.70, 0.45 | -y (-90) | the hold out of reach (46.9 mm) | the hold out of reach (45.2 mm) | the hold out of reach (43.4 mm) | no |
| 1.30, 0.70, 0.45 | +x (0) | the hold out of reach (46.9 mm) | the hold out of reach (45.2 mm) | the hold out of reach (43.4 mm) | no |
| 1.30, 0.70, 0.45 | -x (180) | the hold out of reach (46.9 mm) | the hold out of reach (45.2 mm) | the hold out of reach (43.4 mm) | no |
| 1.30, 0.75, 0.45 | +y (90) | the hold out of reach (51.5 mm) | the hold out of reach (51.0 mm) | the hold out of reach (50.0 mm) | no |
| 1.30, 0.75, 0.45 | -y (-90) | the hold out of reach (51.5 mm) | the hold out of reach (51.0 mm) | the hold out of reach (50.0 mm) | no |
| 1.30, 0.75, 0.45 | +x (0) | the hold out of reach (51.5 mm) | the hold out of reach (51.0 mm) | the hold out of reach (50.0 mm) | no |
| 1.30, 0.75, 0.45 | -x (180) | the hold out of reach (51.5 mm) | the hold out of reach (51.0 mm) | the hold out of reach (50.0 mm) | no |
| 1.30, 0.80, 0.45 | +y (90) | the hold out of reach (54.2 mm) | the hold out of reach (54.9 mm) | the hold out of reach (55.6 mm) | no |
| 1.30, 0.80, 0.45 | -y (-90) | the hold out of reach (54.2 mm) | the hold out of reach (54.9 mm) | the hold out of reach (55.6 mm) | no |
| 1.30, 0.80, 0.45 | +x (0) | the hold out of reach (54.2 mm) | the hold out of reach (54.9 mm) | the hold out of reach (55.6 mm) | no |
| 1.30, 0.80, 0.45 | -x (180) | the hold out of reach (54.2 mm) | the hold out of reach (54.9 mm) | the hold out of reach (55.6 mm) | no |
| 1.30, 0.85, 0.45 | +y (90) | the hold out of reach (56.6 mm) | the hold out of reach (59.6 mm) | the hold out of reach (46.5 mm) | no |
| 1.30, 0.85, 0.45 | -y (-90) | the hold out of reach (56.6 mm) | the hold out of reach (59.6 mm) | the hold out of reach (46.5 mm) | no |
| 1.30, 0.85, 0.45 | +x (0) | the hold out of reach (56.6 mm) | the hold out of reach (59.6 mm) | the hold out of reach (46.5 mm) | no |
| 1.30, 0.85, 0.45 | -x (180) | the hold out of reach (56.6 mm) | the hold out of reach (59.6 mm) | the hold out of reach (46.5 mm) | no |
| 1.30, 0.90, 0.45 | +y (90) | the hold out of reach (54.8 mm) | the hold out of reach (44.4 mm) | the hold out of reach (41.2 mm) | no |
| 1.30, 0.90, 0.45 | -y (-90) | the hold out of reach (54.8 mm) | the hold out of reach (44.4 mm) | the hold out of reach (41.2 mm) | no |
| 1.30, 0.90, 0.45 | +x (0) | the hold out of reach (54.8 mm) | the hold out of reach (44.4 mm) | the hold out of reach (41.2 mm) | no |
| 1.30, 0.90, 0.45 | -x (180) | the hold out of reach (54.8 mm) | the hold out of reach (44.4 mm) | the hold out of reach (41.2 mm) | no |
| 1.30, 0.95, 0.45 | +y (90) | the hold out of reach (47.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (58.0 mm) | no |
| 1.30, 0.95, 0.45 | -y (-90) | the hold out of reach (47.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (58.0 mm) | no |
| 1.30, 0.95, 0.45 | +x (0) | the hold out of reach (47.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (58.0 mm) | no |
| 1.30, 0.95, 0.45 | -x (180) | the hold out of reach (47.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (58.0 mm) | no |
| 1.35, 0.45, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 11.85 mm), 0.300/0.230, 0.065, 0.454, -0.022 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 11.88 mm), 0.289/0.211, 0.055, 0.449, -0.021 FAILS reach+margin+elbow | 3.6 deg (arm4) (wrist 22.81 mm), 0.284/0.207, 0.059, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.45 | -y (-90) | -79.6 deg (arm1) (wrist 11.85 mm), 0.300/0.230, 0.065, 0.454, -0.022 FAILS reach+margin+elbow | -79.6 deg (arm1) (wrist 11.88 mm), 0.289/0.211, 0.055, 0.449, -0.021 FAILS reach+margin+elbow | -79.6 deg (arm1) (wrist 22.81 mm), 0.284/0.207, 0.059, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 11.85 mm), 0.300/0.230, 0.065, 0.454, -0.022 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 11.88 mm), 0.289/0.211, 0.055, 0.449, -0.021 FAILS reach+margin+elbow | 3.6 deg (arm4) (wrist 22.81 mm), 0.284/0.207, 0.059, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 11.85 mm), 0.300/0.230, 0.065, 0.454, -0.022 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 11.88 mm), 0.289/0.211, 0.055, 0.449, -0.021 FAILS reach+margin+elbow | 3.6 deg (arm4) (wrist 22.81 mm), 0.284/0.207, 0.059, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.45 | +y (90) | the hold out of reach (3.4 mm) | 1.1 deg (arm4) (wrist 12.71 mm), 0.289/0.211, 0.052, 0.447, 0.029 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.99 mm), 0.283/0.200, 0.047, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.45 | -y (-90) | the hold out of reach (3.4 mm) | -88.4 deg (arm1) (wrist 12.71 mm), 0.289/0.211, 0.052, 0.447, 0.029 FAILS reach+margin | -88.4 deg (arm1) (wrist 7.99 mm), 0.283/0.200, 0.047, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.45 | +x (0) | the hold out of reach (3.4 mm) | 1.1 deg (arm4) (wrist 12.71 mm), 0.289/0.211, 0.052, 0.447, 0.029 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.99 mm), 0.283/0.200, 0.047, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.45 | -x (180) | the hold out of reach (3.4 mm) | 1.1 deg (arm4) (wrist 12.71 mm), 0.289/0.211, 0.052, 0.447, 0.029 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.99 mm), 0.283/0.200, 0.047, 0.445, -0.019 FAILS reach+margin+elbow | no |
| 1.35, 0.55, 0.45 | +y (90) | the hold out of reach (14.1 mm) | the hold out of reach (9.2 mm) | the hold out of reach (5.5 mm) | no |
| 1.35, 0.55, 0.45 | -y (-90) | the hold out of reach (14.1 mm) | the hold out of reach (9.2 mm) | the hold out of reach (5.5 mm) | no |
| 1.35, 0.55, 0.45 | +x (0) | the hold out of reach (14.1 mm) | the hold out of reach (9.2 mm) | the hold out of reach (5.5 mm) | no |
| 1.35, 0.55, 0.45 | -x (180) | the hold out of reach (14.1 mm) | the hold out of reach (9.2 mm) | the hold out of reach (5.5 mm) | no |
| 1.35, 0.60, 0.45 | +y (90) | the hold out of reach (23.9 mm) | the hold out of reach (20.0 mm) | the hold out of reach (16.9 mm) | no |
| 1.35, 0.60, 0.45 | -y (-90) | the hold out of reach (23.9 mm) | the hold out of reach (20.0 mm) | the hold out of reach (16.9 mm) | no |
| 1.35, 0.60, 0.45 | +x (0) | the hold out of reach (23.9 mm) | the hold out of reach (20.0 mm) | the hold out of reach (16.9 mm) | no |
| 1.35, 0.60, 0.45 | -x (180) | the hold out of reach (23.9 mm) | the hold out of reach (20.0 mm) | the hold out of reach (16.9 mm) | no |
| 1.35, 0.65, 0.45 | +y (90) | the hold out of reach (32.4 mm) | the hold out of reach (29.5 mm) | the hold out of reach (27.0 mm) | no |
| 1.35, 0.65, 0.45 | -y (-90) | the hold out of reach (32.4 mm) | the hold out of reach (29.5 mm) | the hold out of reach (27.0 mm) | no |
| 1.35, 0.65, 0.45 | +x (0) | the hold out of reach (32.4 mm) | the hold out of reach (29.5 mm) | the hold out of reach (27.0 mm) | no |
| 1.35, 0.65, 0.45 | -x (180) | the hold out of reach (32.4 mm) | the hold out of reach (29.5 mm) | the hold out of reach (27.0 mm) | no |
| 1.35, 0.70, 0.45 | +y (90) | the hold out of reach (39.0 mm) | the hold out of reach (37.1 mm) | the hold out of reach (35.3 mm) | no |
| 1.35, 0.70, 0.45 | -y (-90) | the hold out of reach (39.0 mm) | the hold out of reach (37.1 mm) | the hold out of reach (35.3 mm) | no |
| 1.35, 0.70, 0.45 | +x (0) | the hold out of reach (39.0 mm) | the hold out of reach (37.1 mm) | the hold out of reach (35.3 mm) | no |
| 1.35, 0.70, 0.45 | -x (180) | the hold out of reach (39.0 mm) | the hold out of reach (37.1 mm) | the hold out of reach (35.3 mm) | no |
| 1.35, 0.75, 0.45 | +y (90) | the hold out of reach (43.9 mm) | the hold out of reach (43.1 mm) | the hold out of reach (42.5 mm) | no |
| 1.35, 0.75, 0.45 | -y (-90) | the hold out of reach (43.9 mm) | the hold out of reach (43.1 mm) | the hold out of reach (42.5 mm) | no |
| 1.35, 0.75, 0.45 | +x (0) | the hold out of reach (43.9 mm) | the hold out of reach (43.1 mm) | the hold out of reach (42.5 mm) | no |
| 1.35, 0.75, 0.45 | -x (180) | the hold out of reach (43.9 mm) | the hold out of reach (43.1 mm) | the hold out of reach (42.5 mm) | no |
| 1.35, 0.80, 0.45 | +y (90) | the hold out of reach (48.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (37.7 mm) | no |
| 1.35, 0.80, 0.45 | -y (-90) | the hold out of reach (48.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (37.7 mm) | no |
| 1.35, 0.80, 0.45 | +x (0) | the hold out of reach (48.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (37.7 mm) | no |
| 1.35, 0.80, 0.45 | -x (180) | the hold out of reach (48.0 mm) | the hold out of reach (50.6 mm) | the hold out of reach (37.7 mm) | no |
| 1.35, 0.85, 0.45 | +y (90) | the hold out of reach (50.1 mm) | the hold out of reach (36.7 mm) | the hold out of reach (31.3 mm) | no |
| 1.35, 0.85, 0.45 | -y (-90) | the hold out of reach (50.1 mm) | the hold out of reach (36.7 mm) | the hold out of reach (31.3 mm) | no |
| 1.35, 0.85, 0.45 | +x (0) | the hold out of reach (50.1 mm) | the hold out of reach (36.7 mm) | the hold out of reach (31.3 mm) | no |
| 1.35, 0.85, 0.45 | -x (180) | the hold out of reach (50.1 mm) | the hold out of reach (36.7 mm) | the hold out of reach (31.3 mm) | no |
| 1.35, 0.90, 0.45 | +y (90) | the hold out of reach (38.7 mm) | the hold out of reach (39.7 mm) | the hold out of reach (46.5 mm) | no |
| 1.35, 0.90, 0.45 | -y (-90) | the hold out of reach (38.7 mm) | the hold out of reach (39.7 mm) | the hold out of reach (46.5 mm) | no |
| 1.35, 0.90, 0.45 | +x (0) | the hold out of reach (38.7 mm) | the hold out of reach (39.7 mm) | the hold out of reach (46.5 mm) | no |
| 1.35, 0.90, 0.45 | -x (180) | the hold out of reach (38.7 mm) | the hold out of reach (39.7 mm) | the hold out of reach (46.5 mm) | no |
| 1.35, 0.95, 0.45 | +y (90) | the hold out of reach (51.7 mm) | the hold out of reach (60.5 mm) | the hold out of reach (68.3 mm) | no |
| 1.35, 0.95, 0.45 | -y (-90) | the hold out of reach (51.7 mm) | the hold out of reach (60.5 mm) | the hold out of reach (68.3 mm) | no |
| 1.35, 0.95, 0.45 | +x (0) | the hold out of reach (51.7 mm) | the hold out of reach (60.5 mm) | the hold out of reach (68.3 mm) | no |
| 1.35, 0.95, 0.45 | -x (180) | the hold out of reach (51.7 mm) | the hold out of reach (60.5 mm) | the hold out of reach (68.3 mm) | no |
| 1.40, 0.40, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 2.14 mm), 0.300/0.230, 0.065, 0.454, 0.025 FAILS reach+margin | 7.4 deg (arm4) (wrist 4.62 mm), 0.289/0.211, 0.053, 0.449, -0.015 FAILS reach+margin+elbow | 13.8 deg (arm3) (wrist 16.29 mm), 0.283/0.207, 0.058, 0.445, -0.015 FAILS reach+elbow | no |
| 1.40, 0.40, 0.45 | -y (-90) | -73.7 deg (arm1) (wrist 2.14 mm), 0.300/0.230, 0.065, 0.454, 0.025 FAILS reach+margin | -73.7 deg (arm1) (wrist 4.62 mm), 0.289/0.211, 0.053, 0.449, -0.015 FAILS reach+margin+elbow | -73.7 deg (arm1) (wrist 16.29 mm), 0.283/0.207, 0.058, 0.445, -0.015 FAILS reach+margin+elbow | no |
| 1.40, 0.40, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 2.14 mm), 0.300/0.230, 0.065, 0.454, 0.025 FAILS reach+margin | 7.4 deg (arm4) (wrist 4.62 mm), 0.289/0.211, 0.053, 0.449, -0.015 FAILS reach+margin+elbow | 13.8 deg (arm3) (wrist 16.29 mm), 0.283/0.207, 0.058, 0.445, -0.015 FAILS reach+elbow | no |
| 1.40, 0.40, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 2.14 mm), 0.300/0.230, 0.065, 0.454, 0.025 FAILS reach+margin | 7.4 deg (arm4) (wrist 4.62 mm), 0.289/0.211, 0.053, 0.449, -0.015 FAILS reach+margin+elbow | 13.6 deg (arm1) (wrist 16.29 mm), 0.283/0.207, 0.058, 0.445, -0.015 FAILS reach+elbow | no |
| 1.40, 0.45, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 9.55 mm), 0.300/0.230, 0.065, 0.454, 0.077 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.065 FAILS reach+margin | 4.3 deg (arm4), 0.284/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.40, 0.45, 0.45 | -y (-90) | -81.0 deg (arm1) (wrist 9.55 mm), 0.300/0.230, 0.065, 0.454, 0.077 FAILS reach+margin | -81.0 deg (arm1) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.065 FAILS reach+margin | -81.0 deg (arm1), 0.284/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.40, 0.45, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 9.55 mm), 0.300/0.230, 0.065, 0.454, 0.077 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.065 FAILS reach+margin | 4.3 deg (arm4), 0.284/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.40, 0.45, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 9.55 mm), 0.300/0.230, 0.065, 0.454, 0.077 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.065 FAILS reach+margin | 4.3 deg (arm4), 0.284/0.200, 0.047, 0.445, 0.044 FAILS margin | no |
| 1.40, 0.50, 0.45 | +y (90) | the hold out of reach (2.2 mm) | 1.1 deg (arm4) (wrist 10.58 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.35 mm), 0.284/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.40, 0.50, 0.45 | -y (-90) | the hold out of reach (2.2 mm) | -88.6 deg (arm1) (wrist 10.58 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | -88.6 deg (arm1) (wrist 6.35 mm), 0.284/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.40, 0.50, 0.45 | +x (0) | the hold out of reach (2.2 mm) | 1.1 deg (arm4) (wrist 10.58 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.35 mm), 0.284/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.40, 0.50, 0.45 | -x (180) | the hold out of reach (2.2 mm) | 1.1 deg (arm4) (wrist 10.58 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.35 mm), 0.284/0.200, 0.047, 0.445, 0.082 FAILS reach+margin | no |
| 1.40, 0.55, 0.45 | +y (90) | the hold out of reach (11.2 mm) | the hold out of reach (6.4 mm) | the hold out of reach (2.8 mm) | no |
| 1.40, 0.55, 0.45 | -y (-90) | the hold out of reach (11.2 mm) | the hold out of reach (6.4 mm) | the hold out of reach (2.8 mm) | no |
| 1.40, 0.55, 0.45 | +x (0) | the hold out of reach (11.2 mm) | the hold out of reach (6.4 mm) | the hold out of reach (2.8 mm) | no |
| 1.40, 0.55, 0.45 | -x (180) | the hold out of reach (11.2 mm) | the hold out of reach (6.4 mm) | the hold out of reach (2.8 mm) | no |
| 1.40, 0.60, 0.45 | +y (90) | the hold out of reach (19.4 mm) | the hold out of reach (15.6 mm) | the hold out of reach (12.4 mm) | no |
| 1.40, 0.60, 0.45 | -y (-90) | the hold out of reach (19.4 mm) | the hold out of reach (15.6 mm) | the hold out of reach (12.4 mm) | no |
| 1.40, 0.60, 0.45 | +x (0) | the hold out of reach (19.4 mm) | the hold out of reach (15.6 mm) | the hold out of reach (12.4 mm) | no |
| 1.40, 0.60, 0.45 | -x (180) | the hold out of reach (19.4 mm) | the hold out of reach (15.6 mm) | the hold out of reach (12.4 mm) | no |
| 1.40, 0.65, 0.45 | +y (90) | the hold out of reach (26.7 mm) | the hold out of reach (23.7 mm) | the hold out of reach (21.2 mm) | no |
| 1.40, 0.65, 0.45 | -y (-90) | the hold out of reach (26.7 mm) | the hold out of reach (23.7 mm) | the hold out of reach (21.2 mm) | no |
| 1.40, 0.65, 0.45 | +x (0) | the hold out of reach (26.7 mm) | the hold out of reach (23.7 mm) | the hold out of reach (21.2 mm) | no |
| 1.40, 0.65, 0.45 | -x (180) | the hold out of reach (26.7 mm) | the hold out of reach (23.7 mm) | the hold out of reach (21.2 mm) | no |
| 1.40, 0.70, 0.45 | +y (90) | the hold out of reach (32.9 mm) | the hold out of reach (31.0 mm) | the hold out of reach (29.5 mm) | no |
| 1.40, 0.70, 0.45 | -y (-90) | the hold out of reach (32.9 mm) | the hold out of reach (31.0 mm) | the hold out of reach (29.5 mm) | no |
| 1.40, 0.70, 0.45 | +x (0) | the hold out of reach (32.9 mm) | the hold out of reach (31.0 mm) | the hold out of reach (29.5 mm) | no |
| 1.40, 0.70, 0.45 | -x (180) | the hold out of reach (32.9 mm) | the hold out of reach (31.0 mm) | the hold out of reach (29.5 mm) | no |
| 1.40, 0.75, 0.45 | +y (90) | the hold out of reach (38.6 mm) | the hold out of reach (38.0 mm) | the hold out of reach (23.0 mm) | no |
| 1.40, 0.75, 0.45 | -y (-90) | the hold out of reach (38.6 mm) | the hold out of reach (38.0 mm) | the hold out of reach (23.0 mm) | no |
| 1.40, 0.75, 0.45 | +x (0) | the hold out of reach (38.6 mm) | the hold out of reach (38.0 mm) | the hold out of reach (23.0 mm) | no |
| 1.40, 0.75, 0.45 | -x (180) | the hold out of reach (38.6 mm) | the hold out of reach (38.0 mm) | the hold out of reach (23.0 mm) | no |
| 1.40, 0.80, 0.45 | +y (90) | the hold out of reach (39.3 mm) | the hold out of reach (25.4 mm) | the hold out of reach (21.9 mm) | no |
| 1.40, 0.80, 0.45 | -y (-90) | the hold out of reach (39.3 mm) | the hold out of reach (25.4 mm) | the hold out of reach (21.9 mm) | no |
| 1.40, 0.80, 0.45 | +x (0) | the hold out of reach (39.3 mm) | the hold out of reach (25.4 mm) | the hold out of reach (21.9 mm) | no |
| 1.40, 0.80, 0.45 | -x (180) | the hold out of reach (39.3 mm) | the hold out of reach (25.4 mm) | the hold out of reach (21.9 mm) | no |
| 1.40, 0.85, 0.45 | +y (90) | the hold out of reach (29.8 mm) | the hold out of reach (31.9 mm) | the hold out of reach (40.6 mm) | no |
| 1.40, 0.85, 0.45 | -y (-90) | the hold out of reach (29.8 mm) | the hold out of reach (31.9 mm) | the hold out of reach (40.6 mm) | no |
| 1.40, 0.85, 0.45 | +x (0) | the hold out of reach (29.8 mm) | the hold out of reach (31.9 mm) | the hold out of reach (40.6 mm) | no |
| 1.40, 0.85, 0.45 | -x (180) | the hold out of reach (29.8 mm) | the hold out of reach (31.9 mm) | the hold out of reach (40.6 mm) | no |
| 1.40, 0.90, 0.45 | +y (90) | the hold out of reach (43.3 mm) | the hold out of reach (51.1 mm) | the hold out of reach (59.1 mm) | no |
| 1.40, 0.90, 0.45 | -y (-90) | the hold out of reach (43.3 mm) | the hold out of reach (51.1 mm) | the hold out of reach (59.1 mm) | no |
| 1.40, 0.90, 0.45 | +x (0) | the hold out of reach (43.3 mm) | the hold out of reach (51.1 mm) | the hold out of reach (59.1 mm) | no |
| 1.40, 0.90, 0.45 | -x (180) | the hold out of reach (43.3 mm) | the hold out of reach (51.1 mm) | the hold out of reach (59.1 mm) | no |
| 1.40, 0.95, 0.45 | +y (90) | the hold out of reach (61.7 mm) | the hold out of reach (73.5 mm) | the hold out of reach (84.3 mm) | no |
| 1.40, 0.95, 0.45 | -y (-90) | the hold out of reach (61.7 mm) | the hold out of reach (73.5 mm) | the hold out of reach (84.3 mm) | no |
| 1.40, 0.95, 0.45 | +x (0) | the hold out of reach (61.7 mm) | the hold out of reach (73.5 mm) | the hold out of reach (84.3 mm) | no |
| 1.40, 0.95, 0.45 | -x (180) | the hold out of reach (61.7 mm) | the hold out of reach (73.5 mm) | the hold out of reach (84.3 mm) | no |
| 1.45, 0.40, 0.45 | +y (90) | 2.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 10.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 16.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.053 | no |
| 1.45, 0.40, 0.45 | -y (-90) | -75.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | -75.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | -75.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.053 FAILS margin | no |
| 1.45, 0.40, 0.45 | +x (0) | 2.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 10.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 14.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.053 | no |
| 1.45, 0.40, 0.45 | -x (180) | 2.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 10.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 16.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.053 | no |
| 1.45, 0.45, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 6.06 mm), 0.300/0.230, 0.065, 0.454, 0.118 FAILS reach+margin | 1.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.110 FAILS margin | 7.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.098 FAILS margin | no |
| 1.45, 0.45, 0.45 | -y (-90) | -82.0 deg (arm1) (wrist 6.06 mm), 0.300/0.230, 0.065, 0.454, 0.118 FAILS reach+margin | -82.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.110 FAILS margin | -82.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.098 FAILS margin | no |
| 1.45, 0.45, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 6.06 mm), 0.300/0.230, 0.065, 0.454, 0.118 FAILS reach+margin | 1.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.110 FAILS margin | 7.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.098 FAILS margin | no |
| 1.45, 0.45, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 6.06 mm), 0.300/0.230, 0.065, 0.454, 0.118 FAILS reach+margin | 1.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.110 FAILS margin | 7.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.098 FAILS margin | no |
| 1.45, 0.50, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 12.68 mm), 0.300/0.230, 0.065, 0.453, 0.137 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.49 mm), 0.289/0.211, 0.052, 0.449, 0.131 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.55 mm), 0.283/0.200, 0.047, 0.445, 0.122 FAILS reach+margin | no |
| 1.45, 0.50, 0.45 | -y (-90) | -88.8 deg (arm1) (wrist 12.68 mm), 0.300/0.230, 0.065, 0.453, 0.137 FAILS reach+margin | -88.8 deg (arm1) (wrist 7.49 mm), 0.289/0.211, 0.052, 0.449, 0.131 FAILS reach+margin | -88.8 deg (arm1) (wrist 3.55 mm), 0.283/0.200, 0.047, 0.445, 0.122 FAILS reach+margin | no |
| 1.45, 0.50, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 12.68 mm), 0.300/0.230, 0.065, 0.453, 0.137 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.49 mm), 0.289/0.211, 0.052, 0.449, 0.131 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.55 mm), 0.283/0.200, 0.047, 0.445, 0.122 FAILS reach+margin | no |
| 1.45, 0.50, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 12.68 mm), 0.300/0.230, 0.065, 0.453, 0.137 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.49 mm), 0.289/0.211, 0.052, 0.449, 0.131 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.55 mm), 0.283/0.200, 0.047, 0.445, 0.122 FAILS reach+margin | no |
| 1.45, 0.55, 0.45 | +y (90) | the hold out of reach (7.7 mm) | the hold out of reach (2.9 mm) | 1.1 deg (arm4) (wrist 11.09 mm), 0.283/0.200, 0.047, 0.439, 0.106 FAILS reach+margin | no |
| 1.45, 0.55, 0.45 | -y (-90) | the hold out of reach (7.7 mm) | the hold out of reach (2.9 mm) | -95.5 deg (arm1) (wrist 11.09 mm), 0.283/0.200, 0.047, 0.439, 0.106 FAILS reach+margin | no |
| 1.45, 0.55, 0.45 | +x (0) | the hold out of reach (7.7 mm) | the hold out of reach (2.9 mm) | -5.5 deg (arm1) (wrist 11.09 mm), 0.283/0.200, 0.047, 0.439, 0.106 FAILS reach+margin | no |
| 1.45, 0.55, 0.45 | -x (180) | the hold out of reach (7.7 mm) | the hold out of reach (2.9 mm) | 1.1 deg (arm4) (wrist 11.09 mm), 0.283/0.200, 0.047, 0.439, 0.106 FAILS reach+margin | no |
| 1.45, 0.60, 0.45 | +y (90) | the hold out of reach (15.2 mm) | the hold out of reach (11.1 mm) | the hold out of reach (7.6 mm) | no |
| 1.45, 0.60, 0.45 | -y (-90) | the hold out of reach (15.2 mm) | the hold out of reach (11.1 mm) | the hold out of reach (7.6 mm) | no |
| 1.45, 0.60, 0.45 | +x (0) | the hold out of reach (15.2 mm) | the hold out of reach (11.1 mm) | the hold out of reach (7.6 mm) | no |
| 1.45, 0.60, 0.45 | -x (180) | the hold out of reach (15.2 mm) | the hold out of reach (11.1 mm) | the hold out of reach (7.6 mm) | no |
| 1.45, 0.65, 0.45 | +y (90) | the hold out of reach (22.1 mm) | the hold out of reach (19.0 mm) | the hold out of reach (17.0 mm) | no |
| 1.45, 0.65, 0.45 | -y (-90) | the hold out of reach (22.1 mm) | the hold out of reach (19.0 mm) | the hold out of reach (17.0 mm) | no |
| 1.45, 0.65, 0.45 | +x (0) | the hold out of reach (22.1 mm) | the hold out of reach (19.0 mm) | the hold out of reach (17.0 mm) | no |
| 1.45, 0.65, 0.45 | -x (180) | the hold out of reach (22.1 mm) | the hold out of reach (19.0 mm) | the hold out of reach (17.0 mm) | no |
| 1.45, 0.70, 0.45 | +y (90) | the hold out of reach (29.3 mm) | the hold out of reach (16.1 mm) | the hold out of reach (5.8 mm) | no |
| 1.45, 0.70, 0.45 | -y (-90) | the hold out of reach (29.3 mm) | the hold out of reach (16.1 mm) | the hold out of reach (5.8 mm) | no |
| 1.45, 0.70, 0.45 | +x (0) | the hold out of reach (29.3 mm) | the hold out of reach (16.1 mm) | the hold out of reach (5.8 mm) | no |
| 1.45, 0.70, 0.45 | -x (180) | the hold out of reach (29.3 mm) | the hold out of reach (16.1 mm) | the hold out of reach (5.8 mm) | no |
| 1.45, 0.75, 0.45 | +y (90) | the hold out of reach (21.9 mm) | the hold out of reach (13.8 mm) | the hold out of reach (21.8 mm) | no |
| 1.45, 0.75, 0.45 | -y (-90) | the hold out of reach (21.9 mm) | the hold out of reach (13.8 mm) | the hold out of reach (21.8 mm) | no |
| 1.45, 0.75, 0.45 | +x (0) | the hold out of reach (21.9 mm) | the hold out of reach (13.8 mm) | the hold out of reach (21.8 mm) | no |
| 1.45, 0.75, 0.45 | -x (180) | the hold out of reach (21.9 mm) | the hold out of reach (13.8 mm) | the hold out of reach (21.8 mm) | no |
| 1.45, 0.80, 0.45 | +y (90) | the hold out of reach (21.8 mm) | the hold out of reach (29.5 mm) | the hold out of reach (33.9 mm) | no |
| 1.45, 0.80, 0.45 | -y (-90) | the hold out of reach (21.8 mm) | the hold out of reach (29.5 mm) | the hold out of reach (33.9 mm) | no |
| 1.45, 0.80, 0.45 | +x (0) | the hold out of reach (21.8 mm) | the hold out of reach (29.5 mm) | the hold out of reach (33.9 mm) | no |
| 1.45, 0.80, 0.45 | -x (180) | the hold out of reach (21.8 mm) | the hold out of reach (29.5 mm) | the hold out of reach (33.9 mm) | no |
| 1.45, 0.85, 0.45 | +y (90) | the hold out of reach (36.0 mm) | the hold out of reach (44.6 mm) | the hold out of reach (54.7 mm) | no |
| 1.45, 0.85, 0.45 | -y (-90) | the hold out of reach (36.0 mm) | the hold out of reach (44.6 mm) | the hold out of reach (54.7 mm) | no |
| 1.45, 0.85, 0.45 | +x (0) | the hold out of reach (36.0 mm) | the hold out of reach (44.6 mm) | the hold out of reach (54.7 mm) | no |
| 1.45, 0.85, 0.45 | -x (180) | the hold out of reach (36.0 mm) | the hold out of reach (44.6 mm) | the hold out of reach (54.7 mm) | no |
| 1.50, 0.35, 0.45 | +y (90) | 13.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.084 | 22.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.067 | 27.6 deg (arm3), 0.283/0.200, 0.047, 0.445, 0.031 | yes |
| 1.50, 0.35, 0.45 | -y (-90) | -71.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.084 FAILS margin | -71.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.067 FAILS margin | -71.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.031 FAILS margin | no |
| 1.50, 0.35, 0.45 | +x (0) | 13.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.084 | 18.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.067 | 18.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.031 | yes |
| 1.50, 0.35, 0.45 | -x (180) | 13.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.084 | 22.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.067 | 24.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.031 | yes |
| 1.50, 0.40, 0.45 | +y (90) | 8.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 15.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.102 | 21.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.088 | no |
| 1.50, 0.40, 0.45 | -y (-90) | -77.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | -77.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.102 FAILS margin | -77.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.088 FAILS margin | no |
| 1.50, 0.40, 0.45 | +x (0) | 8.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 13.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.102 | 13.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.088 | no |
| 1.50, 0.40, 0.45 | -x (180) | 8.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 15.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.102 | 21.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.088 | no |
| 1.50, 0.45, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 1.07 mm), 0.300/0.230, 0.065, 0.454, 0.115 FAILS reach+margin | 6.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.103 FAILS margin | 12.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.089 | no |
| 1.50, 0.45, 0.45 | -y (-90) | -82.9 deg (arm1) (wrist 1.07 mm), 0.300/0.230, 0.065, 0.454, 0.115 FAILS reach+margin | -82.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.103 FAILS margin | -82.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.089 FAILS margin | no |
| 1.50, 0.45, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 1.07 mm), 0.300/0.230, 0.065, 0.454, 0.115 FAILS reach+margin | 6.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.103 FAILS margin | 7.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.089 FAILS margin | no |
| 1.50, 0.45, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 1.07 mm), 0.300/0.230, 0.065, 0.454, 0.115 FAILS reach+margin | 6.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.103 FAILS margin | 12.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.089 | no |
| 1.50, 0.50, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 8.14 mm), 0.300/0.230, 0.065, 0.454, 0.107 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.07 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 2.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.081 FAILS margin | no |
| 1.50, 0.50, 0.45 | -y (-90) | -88.9 deg (arm1) (wrist 8.14 mm), 0.300/0.230, 0.065, 0.454, 0.107 FAILS reach+margin | -88.9 deg (arm1) (wrist 3.07 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | -88.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.081 FAILS margin | no |
| 1.50, 0.50, 0.45 | +x (0) | 1.1 deg (arm1) (wrist 8.14 mm), 0.300/0.230, 0.065, 0.454, 0.107 FAILS reach+margin | 1.1 deg (arm1) (wrist 3.07 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 1.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.081 FAILS margin | no |
| 1.50, 0.50, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 8.14 mm), 0.300/0.230, 0.065, 0.454, 0.107 FAILS reach+margin | 1.1 deg (arm4) (wrist 3.07 mm), 0.289/0.211, 0.052, 0.449, 0.094 FAILS reach+margin | 2.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.081 FAILS margin | no |
| 1.50, 0.55, 0.45 | +y (90) | the hold out of reach (2.8 mm) | 1.1 deg (arm4) (wrist 10.04 mm), 0.289/0.211, 0.052, 0.448, 0.075 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.59 mm), 0.283/0.200, 0.047, 0.445, 0.060 FAILS reach+margin | no |
| 1.50, 0.55, 0.45 | -y (-90) | the hold out of reach (2.8 mm) | -94.9 deg (arm1) (wrist 10.04 mm), 0.289/0.211, 0.052, 0.448, 0.075 FAILS reach+margin | -94.9 deg (arm1) (wrist 6.59 mm), 0.283/0.200, 0.047, 0.445, 0.060 FAILS reach+margin | no |
| 1.50, 0.55, 0.45 | +x (0) | the hold out of reach (2.8 mm) | -4.9 deg (arm1) (wrist 10.04 mm), 0.289/0.211, 0.052, 0.448, 0.075 FAILS reach+margin | -4.9 deg (arm1) (wrist 6.59 mm), 0.283/0.200, 0.047, 0.445, 0.060 FAILS reach+margin | no |
| 1.50, 0.55, 0.45 | -x (180) | the hold out of reach (2.8 mm) | 1.1 deg (arm4) (wrist 10.04 mm), 0.289/0.211, 0.052, 0.448, 0.075 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.59 mm), 0.283/0.200, 0.047, 0.445, 0.060 FAILS reach+margin | no |
| 1.50, 0.60, 0.45 | +y (90) | the hold out of reach (10.5 mm) | the hold out of reach (4.7 mm) | 1.1 deg (arm4) (wrist 13.65 mm), 0.283/0.200, 0.047, 0.435, 0.015 FAILS reach+margin | no |
| 1.50, 0.60, 0.45 | -y (-90) | the hold out of reach (10.5 mm) | the hold out of reach (4.7 mm) | -100.9 deg (arm1) (wrist 13.65 mm), 0.283/0.200, 0.047, 0.435, 0.015 FAILS reach+margin | no |
| 1.50, 0.60, 0.45 | +x (0) | the hold out of reach (10.5 mm) | the hold out of reach (4.7 mm) | -10.9 deg (arm1) (wrist 13.65 mm), 0.283/0.200, 0.047, 0.435, 0.015 FAILS reach+margin | no |
| 1.50, 0.60, 0.45 | -x (180) | the hold out of reach (10.5 mm) | the hold out of reach (4.7 mm) | 1.1 deg (arm4) (wrist 13.65 mm), 0.283/0.200, 0.047, 0.435, 0.015 FAILS reach+margin | no |
| 1.50, 0.65, 0.45 | +y (90) | the hold out of reach (5.3 mm) | the hold out of reach (3.2 mm) | the hold out of reach (9.1 mm) | no |
| 1.50, 0.65, 0.45 | -y (-90) | the hold out of reach (5.3 mm) | the hold out of reach (3.2 mm) | the hold out of reach (9.1 mm) | no |
| 1.50, 0.65, 0.45 | +x (0) | the hold out of reach (5.3 mm) | the hold out of reach (3.2 mm) | the hold out of reach (9.1 mm) | no |
| 1.50, 0.65, 0.45 | -x (180) | the hold out of reach (5.3 mm) | the hold out of reach (3.2 mm) | the hold out of reach (9.1 mm) | no |
| 1.50, 0.70, 0.45 | +y (90) | the hold out of reach (10.3 mm) | the hold out of reach (17.7 mm) | the hold out of reach (24.4 mm) | no |
| 1.50, 0.70, 0.45 | -y (-90) | the hold out of reach (10.3 mm) | the hold out of reach (17.7 mm) | the hold out of reach (24.4 mm) | no |
| 1.50, 0.70, 0.45 | +x (0) | the hold out of reach (10.3 mm) | the hold out of reach (17.7 mm) | the hold out of reach (24.4 mm) | no |
| 1.50, 0.70, 0.45 | -x (180) | the hold out of reach (10.3 mm) | the hold out of reach (17.7 mm) | the hold out of reach (24.4 mm) | no |
| 1.50, 0.75, 0.45 | +y (90) | the hold out of reach (24.9 mm) | the hold out of reach (34.5 mm) | the hold out of reach (41.2 mm) | no |
| 1.50, 0.75, 0.45 | -y (-90) | the hold out of reach (24.9 mm) | the hold out of reach (34.5 mm) | the hold out of reach (41.2 mm) | no |
| 1.50, 0.75, 0.45 | +x (0) | the hold out of reach (24.9 mm) | the hold out of reach (34.5 mm) | the hold out of reach (41.2 mm) | no |
| 1.50, 0.75, 0.45 | -x (180) | the hold out of reach (24.9 mm) | the hold out of reach (34.5 mm) | the hold out of reach (41.2 mm) | no |
| 1.50, 0.80, 0.45 | +y (90) | the hold out of reach (42.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (59.2 mm) | no |
| 1.50, 0.80, 0.45 | -y (-90) | the hold out of reach (42.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (59.2 mm) | no |
| 1.50, 0.80, 0.45 | +x (0) | the hold out of reach (42.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (59.2 mm) | no |
| 1.50, 0.80, 0.45 | -x (180) | the hold out of reach (42.4 mm) | the hold out of reach (53.5 mm) | the hold out of reach (59.2 mm) | no |
| 1.55, 0.35, 0.45 | +y (90) | 14.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | the hold out of reach (2.7 mm) | the hold out of reach (15.8 mm) | no |
| 1.55, 0.35, 0.45 | -y (-90) | -73.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.045 FAILS margin | the hold out of reach (2.7 mm) | the hold out of reach (15.8 mm) | no |
| 1.55, 0.35, 0.45 | +x (0) | 14.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | the hold out of reach (2.7 mm) | the hold out of reach (15.8 mm) | no |
| 1.55, 0.35, 0.45 | -x (180) | 14.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | the hold out of reach (2.7 mm) | the hold out of reach (15.8 mm) | no |
| 1.55, 0.40, 0.45 | +y (90) | 11.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.060 | 20.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.030 | the hold out of reach (6.2 mm) | no |
| 1.55, 0.40, 0.45 | -y (-90) | -78.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.060 FAILS margin | -78.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.030 FAILS margin | the hold out of reach (6.2 mm) | no |
| 1.55, 0.40, 0.45 | +x (0) | 11.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.060 | 11.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.030 | the hold out of reach (6.2 mm) | no |
| 1.55, 0.40, 0.45 | -x (180) | 11.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.060 | 20.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.030 | the hold out of reach (6.2 mm) | no |
| 1.55, 0.45, 0.45 | +y (90) | 7.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.062 FAILS margin | 15.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.037 | the hold out of reach (2.0 mm) | no |
| 1.55, 0.45, 0.45 | -y (-90) | -83.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.062 FAILS margin | -83.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.037 FAILS margin | the hold out of reach (2.0 mm) | no |
| 1.55, 0.45, 0.45 | +x (0) | 6.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.062 FAILS margin | 6.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.037 FAILS margin | the hold out of reach (2.0 mm) | no |
| 1.55, 0.45, 0.45 | -x (180) | 7.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.062 FAILS margin | 15.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.037 | the hold out of reach (2.0 mm) | no |
| 1.55, 0.50, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 0.70 mm), 0.301/0.230, 0.065, 0.454, 0.052 FAILS reach+margin | 7.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.025 FAILS margin | the hold out of reach (3.5 mm) | no |
| 1.55, 0.50, 0.45 | -y (-90) | -89.0 deg (arm1) (wrist 0.70 mm), 0.301/0.230, 0.065, 0.454, 0.052 FAILS reach+margin | -89.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.025 FAILS margin | the hold out of reach (3.5 mm) | no |
| 1.55, 0.50, 0.45 | +x (0) | 1.0 deg (arm1) (wrist 0.70 mm), 0.301/0.230, 0.065, 0.454, 0.052 FAILS reach+margin | 1.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.025 FAILS margin | the hold out of reach (3.5 mm) | no |
| 1.55, 0.50, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 0.70 mm), 0.301/0.230, 0.065, 0.454, 0.052 FAILS reach+margin | 7.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.025 FAILS margin | the hold out of reach (3.5 mm) | no |
| 1.55, 0.55, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 8.44 mm), 0.301/0.230, 0.065, 0.454, 0.024 FAILS reach+margin | the hold out of reach (1.5 mm) | the hold out of reach (9.9 mm) | no |
| 1.55, 0.55, 0.45 | -y (-90) | -94.5 deg (arm1) (wrist 8.44 mm), 0.301/0.230, 0.065, 0.454, 0.024 FAILS reach+margin | the hold out of reach (1.5 mm) | the hold out of reach (9.9 mm) | no |
| 1.55, 0.55, 0.45 | +x (0) | -4.5 deg (arm1) (wrist 8.44 mm), 0.301/0.230, 0.065, 0.454, 0.024 FAILS reach+margin | the hold out of reach (1.5 mm) | the hold out of reach (9.9 mm) | no |
| 1.55, 0.55, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 8.44 mm), 0.301/0.230, 0.065, 0.454, 0.024 FAILS reach+margin | the hold out of reach (1.5 mm) | the hold out of reach (9.9 mm) | no |
| 1.55, 0.60, 0.45 | +y (90) | the hold out of reach (4.3 mm) | the hold out of reach (11.9 mm) | the hold out of reach (19.7 mm) | no |
| 1.55, 0.60, 0.45 | -y (-90) | the hold out of reach (4.3 mm) | the hold out of reach (11.9 mm) | the hold out of reach (19.7 mm) | no |
| 1.55, 0.60, 0.45 | +x (0) | the hold out of reach (4.3 mm) | the hold out of reach (11.9 mm) | the hold out of reach (19.7 mm) | no |
| 1.55, 0.60, 0.45 | -x (180) | the hold out of reach (4.3 mm) | the hold out of reach (11.9 mm) | the hold out of reach (19.7 mm) | no |
| 1.55, 0.65, 0.45 | +y (90) | the hold out of reach (16.9 mm) | the hold out of reach (24.3 mm) | the hold out of reach (31.8 mm) | no |
| 1.55, 0.65, 0.45 | -y (-90) | the hold out of reach (16.9 mm) | the hold out of reach (24.3 mm) | the hold out of reach (31.8 mm) | no |
| 1.55, 0.65, 0.45 | +x (0) | the hold out of reach (16.9 mm) | the hold out of reach (24.3 mm) | the hold out of reach (31.8 mm) | no |
| 1.55, 0.65, 0.45 | -x (180) | the hold out of reach (16.9 mm) | the hold out of reach (24.3 mm) | the hold out of reach (31.8 mm) | no |
| 1.55, 0.70, 0.45 | +y (90) | the hold out of reach (31.1 mm) | the hold out of reach (38.5 mm) | the hold out of reach (45.9 mm) | no |
| 1.55, 0.70, 0.45 | -y (-90) | the hold out of reach (31.1 mm) | the hold out of reach (38.5 mm) | the hold out of reach (45.9 mm) | no |
| 1.55, 0.70, 0.45 | +x (0) | the hold out of reach (31.1 mm) | the hold out of reach (38.5 mm) | the hold out of reach (45.9 mm) | no |
| 1.55, 0.70, 0.45 | -x (180) | the hold out of reach (31.1 mm) | the hold out of reach (38.5 mm) | the hold out of reach (45.9 mm) | no |
| 1.20, 0.75, 0.50 | +y (90) | the hold out of reach (70.8 mm) | the hold out of reach (74.2 mm) | the hold out of reach (74.9 mm) | no |
| 1.20, 0.75, 0.50 | -y (-90) | the hold out of reach (70.8 mm) | the hold out of reach (74.2 mm) | the hold out of reach (74.9 mm) | no |
| 1.20, 0.75, 0.50 | +x (0) | the hold out of reach (70.8 mm) | the hold out of reach (74.2 mm) | the hold out of reach (74.9 mm) | no |
| 1.20, 0.75, 0.50 | -x (180) | the hold out of reach (70.8 mm) | the hold out of reach (74.2 mm) | the hold out of reach (74.9 mm) | no |
| 1.20, 0.80, 0.50 | +y (90) | the hold out of reach (67.5 mm) | the hold out of reach (72.4 mm) | the hold out of reach (74.4 mm) | no |
| 1.20, 0.80, 0.50 | -y (-90) | the hold out of reach (67.5 mm) | the hold out of reach (72.4 mm) | the hold out of reach (74.4 mm) | no |
| 1.20, 0.80, 0.50 | +x (0) | the hold out of reach (67.5 mm) | the hold out of reach (72.4 mm) | the hold out of reach (74.4 mm) | no |
| 1.20, 0.80, 0.50 | -x (180) | the hold out of reach (67.5 mm) | the hold out of reach (72.4 mm) | the hold out of reach (74.4 mm) | no |
| 1.20, 0.85, 0.50 | +y (90) | the hold out of reach (64.3 mm) | the hold out of reach (69.5 mm) | the hold out of reach (72.1 mm) | no |
| 1.20, 0.85, 0.50 | -y (-90) | the hold out of reach (64.3 mm) | the hold out of reach (69.5 mm) | the hold out of reach (72.1 mm) | no |
| 1.20, 0.85, 0.50 | +x (0) | the hold out of reach (64.3 mm) | the hold out of reach (69.5 mm) | the hold out of reach (72.1 mm) | no |
| 1.20, 0.85, 0.50 | -x (180) | the hold out of reach (64.3 mm) | the hold out of reach (69.5 mm) | the hold out of reach (72.1 mm) | no |
| 1.25, 0.60, 0.50 | +y (90) | the hold out of reach (40.6 mm) | the hold out of reach (36.6 mm) | the hold out of reach (33.4 mm) | no |
| 1.25, 0.60, 0.50 | -y (-90) | the hold out of reach (40.6 mm) | the hold out of reach (36.6 mm) | the hold out of reach (33.4 mm) | no |
| 1.25, 0.60, 0.50 | +x (0) | the hold out of reach (40.6 mm) | the hold out of reach (36.6 mm) | the hold out of reach (33.4 mm) | no |
| 1.25, 0.60, 0.50 | -x (180) | the hold out of reach (40.6 mm) | the hold out of reach (36.6 mm) | the hold out of reach (33.4 mm) | no |
| 1.25, 0.65, 0.50 | +y (90) | the hold out of reach (51.5 mm) | the hold out of reach (49.5 mm) | the hold out of reach (47.4 mm) | no |
| 1.25, 0.65, 0.50 | -y (-90) | the hold out of reach (51.5 mm) | the hold out of reach (49.5 mm) | the hold out of reach (47.4 mm) | no |
| 1.25, 0.65, 0.50 | +x (0) | the hold out of reach (51.5 mm) | the hold out of reach (49.5 mm) | the hold out of reach (47.4 mm) | no |
| 1.25, 0.65, 0.50 | -x (180) | the hold out of reach (51.5 mm) | the hold out of reach (49.5 mm) | the hold out of reach (47.4 mm) | no |
| 1.25, 0.70, 0.50 | +y (90) | the hold out of reach (57.4 mm) | the hold out of reach (57.6 mm) | the hold out of reach (56.8 mm) | no |
| 1.25, 0.70, 0.50 | -y (-90) | the hold out of reach (57.4 mm) | the hold out of reach (57.6 mm) | the hold out of reach (56.8 mm) | no |
| 1.25, 0.70, 0.50 | +x (0) | the hold out of reach (57.4 mm) | the hold out of reach (57.6 mm) | the hold out of reach (56.8 mm) | no |
| 1.25, 0.70, 0.50 | -x (180) | the hold out of reach (57.4 mm) | the hold out of reach (57.6 mm) | the hold out of reach (56.8 mm) | no |
| 1.25, 0.75, 0.50 | +y (90) | the hold out of reach (59.2 mm) | the hold out of reach (61.3 mm) | the hold out of reach (61.7 mm) | no |
| 1.25, 0.75, 0.50 | -y (-90) | the hold out of reach (59.2 mm) | the hold out of reach (61.3 mm) | the hold out of reach (61.7 mm) | no |
| 1.25, 0.75, 0.50 | +x (0) | the hold out of reach (59.2 mm) | the hold out of reach (61.3 mm) | the hold out of reach (61.7 mm) | no |
| 1.25, 0.75, 0.50 | -x (180) | the hold out of reach (59.2 mm) | the hold out of reach (61.3 mm) | the hold out of reach (61.7 mm) | no |
| 1.25, 0.80, 0.50 | +y (90) | the hold out of reach (58.9 mm) | the hold out of reach (62.2 mm) | the hold out of reach (63.4 mm) | no |
| 1.25, 0.80, 0.50 | -y (-90) | the hold out of reach (58.9 mm) | the hold out of reach (62.2 mm) | the hold out of reach (63.4 mm) | no |
| 1.25, 0.80, 0.50 | +x (0) | the hold out of reach (58.9 mm) | the hold out of reach (62.2 mm) | the hold out of reach (63.4 mm) | no |
| 1.25, 0.80, 0.50 | -x (180) | the hold out of reach (58.9 mm) | the hold out of reach (62.2 mm) | the hold out of reach (63.4 mm) | no |
| 1.25, 0.85, 0.50 | +y (90) | the hold out of reach (58.2 mm) | the hold out of reach (61.9 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.85, 0.50 | -y (-90) | the hold out of reach (58.2 mm) | the hold out of reach (61.9 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.85, 0.50 | +x (0) | the hold out of reach (58.2 mm) | the hold out of reach (61.9 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.85, 0.50 | -x (180) | the hold out of reach (58.2 mm) | the hold out of reach (61.9 mm) | the hold out of reach (64.0 mm) | no |
| 1.25, 0.90, 0.50 | +y (90) | the hold out of reach (57.9 mm) | the hold out of reach (62.7 mm) | the hold out of reach (68.8 mm) | no |
| 1.25, 0.90, 0.50 | -y (-90) | the hold out of reach (57.9 mm) | the hold out of reach (62.7 mm) | the hold out of reach (68.8 mm) | no |
| 1.25, 0.90, 0.50 | +x (0) | the hold out of reach (57.9 mm) | the hold out of reach (62.7 mm) | the hold out of reach (68.8 mm) | no |
| 1.25, 0.90, 0.50 | -x (180) | the hold out of reach (57.9 mm) | the hold out of reach (62.7 mm) | the hold out of reach (68.8 mm) | no |
| 1.25, 0.95, 0.50 | +y (90) | the hold out of reach (66.9 mm) | the hold out of reach (58.0 mm) | the hold out of reach (53.0 mm) | no |
| 1.25, 0.95, 0.50 | -y (-90) | the hold out of reach (66.9 mm) | the hold out of reach (58.0 mm) | the hold out of reach (53.0 mm) | no |
| 1.25, 0.95, 0.50 | +x (0) | the hold out of reach (66.9 mm) | the hold out of reach (58.0 mm) | the hold out of reach (53.0 mm) | no |
| 1.25, 0.95, 0.50 | -x (180) | the hold out of reach (66.9 mm) | the hold out of reach (58.0 mm) | the hold out of reach (53.0 mm) | no |
| 1.30, 0.50, 0.50 | +y (90) | the hold out of reach (11.8 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.2 mm) | no |
| 1.30, 0.50, 0.50 | -y (-90) | the hold out of reach (11.8 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.2 mm) | no |
| 1.30, 0.50, 0.50 | +x (0) | the hold out of reach (11.8 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.2 mm) | no |
| 1.30, 0.50, 0.50 | -x (180) | the hold out of reach (11.8 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.2 mm) | no |
| 1.30, 0.55, 0.50 | +y (90) | the hold out of reach (23.3 mm) | the hold out of reach (17.9 mm) | the hold out of reach (14.0 mm) | no |
| 1.30, 0.55, 0.50 | -y (-90) | the hold out of reach (23.3 mm) | the hold out of reach (17.9 mm) | the hold out of reach (14.0 mm) | no |
| 1.30, 0.55, 0.50 | +x (0) | the hold out of reach (23.3 mm) | the hold out of reach (17.9 mm) | the hold out of reach (14.0 mm) | no |
| 1.30, 0.55, 0.50 | -x (180) | the hold out of reach (23.3 mm) | the hold out of reach (17.9 mm) | the hold out of reach (14.0 mm) | no |
| 1.30, 0.60, 0.50 | +y (90) | the hold out of reach (33.8 mm) | the hold out of reach (30.1 mm) | the hold out of reach (27.1 mm) | no |
| 1.30, 0.60, 0.50 | -y (-90) | the hold out of reach (33.8 mm) | the hold out of reach (30.1 mm) | the hold out of reach (27.1 mm) | no |
| 1.30, 0.60, 0.50 | +x (0) | the hold out of reach (33.8 mm) | the hold out of reach (30.1 mm) | the hold out of reach (27.1 mm) | no |
| 1.30, 0.60, 0.50 | -x (180) | the hold out of reach (33.8 mm) | the hold out of reach (30.1 mm) | the hold out of reach (27.1 mm) | no |
| 1.30, 0.65, 0.50 | +y (90) | the hold out of reach (42.0 mm) | the hold out of reach (40.1 mm) | the hold out of reach (38.1 mm) | no |
| 1.30, 0.65, 0.50 | -y (-90) | the hold out of reach (42.0 mm) | the hold out of reach (40.1 mm) | the hold out of reach (38.1 mm) | no |
| 1.30, 0.65, 0.50 | +x (0) | the hold out of reach (42.0 mm) | the hold out of reach (40.1 mm) | the hold out of reach (38.1 mm) | no |
| 1.30, 0.65, 0.50 | -x (180) | the hold out of reach (42.0 mm) | the hold out of reach (40.1 mm) | the hold out of reach (38.1 mm) | no |
| 1.30, 0.70, 0.50 | +y (90) | the hold out of reach (47.4 mm) | the hold out of reach (47.1 mm) | the hold out of reach (46.2 mm) | no |
| 1.30, 0.70, 0.50 | -y (-90) | the hold out of reach (47.4 mm) | the hold out of reach (47.1 mm) | the hold out of reach (46.2 mm) | no |
| 1.30, 0.70, 0.50 | +x (0) | the hold out of reach (47.4 mm) | the hold out of reach (47.1 mm) | the hold out of reach (46.2 mm) | no |
| 1.30, 0.70, 0.50 | -x (180) | the hold out of reach (47.4 mm) | the hold out of reach (47.1 mm) | the hold out of reach (46.2 mm) | no |
| 1.30, 0.75, 0.50 | +y (90) | the hold out of reach (50.4 mm) | the hold out of reach (51.5 mm) | the hold out of reach (51.4 mm) | no |
| 1.30, 0.75, 0.50 | -y (-90) | the hold out of reach (50.4 mm) | the hold out of reach (51.5 mm) | the hold out of reach (51.4 mm) | no |
| 1.30, 0.75, 0.50 | +x (0) | the hold out of reach (50.4 mm) | the hold out of reach (51.5 mm) | the hold out of reach (51.4 mm) | no |
| 1.30, 0.75, 0.50 | -x (180) | the hold out of reach (50.4 mm) | the hold out of reach (51.5 mm) | the hold out of reach (51.4 mm) | no |
| 1.30, 0.80, 0.50 | +y (90) | the hold out of reach (51.9 mm) | the hold out of reach (53.9 mm) | the hold out of reach (54.6 mm) | no |
| 1.30, 0.80, 0.50 | -y (-90) | the hold out of reach (51.9 mm) | the hold out of reach (53.9 mm) | the hold out of reach (54.6 mm) | no |
| 1.30, 0.80, 0.50 | +x (0) | the hold out of reach (51.9 mm) | the hold out of reach (53.9 mm) | the hold out of reach (54.6 mm) | no |
| 1.30, 0.80, 0.50 | -x (180) | the hold out of reach (51.9 mm) | the hold out of reach (53.9 mm) | the hold out of reach (54.6 mm) | no |
| 1.30, 0.85, 0.50 | +y (90) | the hold out of reach (53.0 mm) | the hold out of reach (55.9 mm) | the hold out of reach (58.5 mm) | no |
| 1.30, 0.85, 0.50 | -y (-90) | the hold out of reach (53.0 mm) | the hold out of reach (55.9 mm) | the hold out of reach (58.5 mm) | no |
| 1.30, 0.85, 0.50 | +x (0) | the hold out of reach (53.0 mm) | the hold out of reach (55.9 mm) | the hold out of reach (58.5 mm) | no |
| 1.30, 0.85, 0.50 | -x (180) | the hold out of reach (53.0 mm) | the hold out of reach (55.9 mm) | the hold out of reach (58.5 mm) | no |
| 1.30, 0.90, 0.50 | +y (90) | the hold out of reach (55.8 mm) | the hold out of reach (57.8 mm) | the hold out of reach (49.0 mm) | no |
| 1.30, 0.90, 0.50 | -y (-90) | the hold out of reach (55.8 mm) | the hold out of reach (57.8 mm) | the hold out of reach (49.0 mm) | no |
| 1.30, 0.90, 0.50 | +x (0) | the hold out of reach (55.8 mm) | the hold out of reach (57.8 mm) | the hold out of reach (49.0 mm) | no |
| 1.30, 0.90, 0.50 | -x (180) | the hold out of reach (55.8 mm) | the hold out of reach (57.8 mm) | the hold out of reach (49.0 mm) | no |
| 1.30, 0.95, 0.50 | +y (90) | the hold out of reach (50.5 mm) | the hold out of reach (47.1 mm) | the hold out of reach (47.9 mm) | no |
| 1.30, 0.95, 0.50 | -y (-90) | the hold out of reach (50.5 mm) | the hold out of reach (47.1 mm) | the hold out of reach (47.9 mm) | no |
| 1.30, 0.95, 0.50 | +x (0) | the hold out of reach (50.5 mm) | the hold out of reach (47.1 mm) | the hold out of reach (47.9 mm) | no |
| 1.30, 0.95, 0.50 | -x (180) | the hold out of reach (50.5 mm) | the hold out of reach (47.1 mm) | the hold out of reach (47.9 mm) | no |
| 1.35, 0.45, 0.50 | +y (90) | the hold out of reach (1.9 mm) | 1.1 deg (arm4) (wrist 13.94 mm), 0.289/0.211, 0.052, 0.447, -0.023 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 7.75 mm), 0.284/0.200, 0.048, 0.445, -0.022 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.50 | -y (-90) | the hold out of reach (1.9 mm) | -79.6 deg (arm1) (wrist 13.94 mm), 0.289/0.211, 0.052, 0.447, -0.023 FAILS reach+margin+elbow | -79.6 deg (arm1) (wrist 7.75 mm), 0.284/0.200, 0.048, 0.445, -0.022 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.50 | +x (0) | the hold out of reach (1.9 mm) | 1.1 deg (arm4) (wrist 13.94 mm), 0.289/0.211, 0.052, 0.447, -0.023 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 7.75 mm), 0.284/0.200, 0.048, 0.445, -0.022 FAILS reach+margin+elbow | no |
| 1.35, 0.45, 0.50 | -x (180) | the hold out of reach (1.9 mm) | 1.1 deg (arm4) (wrist 13.94 mm), 0.289/0.211, 0.052, 0.447, -0.023 FAILS reach+margin+elbow | 1.1 deg (arm4) (wrist 7.75 mm), 0.284/0.200, 0.048, 0.445, -0.022 FAILS reach+margin+elbow | no |
| 1.35, 0.50, 0.50 | +y (90) | the hold out of reach (11.1 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.5 mm) | no |
| 1.35, 0.50, 0.50 | -y (-90) | the hold out of reach (11.1 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.5 mm) | no |
| 1.35, 0.50, 0.50 | +x (0) | the hold out of reach (11.1 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.5 mm) | no |
| 1.35, 0.50, 0.50 | -x (180) | the hold out of reach (11.1 mm) | the hold out of reach (4.9 mm) | the hold out of reach (0.5 mm) | no |
| 1.35, 0.55, 0.50 | +y (90) | the hold out of reach (20.2 mm) | the hold out of reach (15.3 mm) | the hold out of reach (11.6 mm) | no |
| 1.35, 0.55, 0.50 | -y (-90) | the hold out of reach (20.2 mm) | the hold out of reach (15.3 mm) | the hold out of reach (11.6 mm) | no |
| 1.35, 0.55, 0.50 | +x (0) | the hold out of reach (20.2 mm) | the hold out of reach (15.3 mm) | the hold out of reach (11.6 mm) | no |
| 1.35, 0.55, 0.50 | -x (180) | the hold out of reach (20.2 mm) | the hold out of reach (15.3 mm) | the hold out of reach (11.6 mm) | no |
| 1.35, 0.60, 0.50 | +y (90) | the hold out of reach (28.4 mm) | the hold out of reach (24.9 mm) | the hold out of reach (22.0 mm) | no |
| 1.35, 0.60, 0.50 | -y (-90) | the hold out of reach (28.4 mm) | the hold out of reach (24.9 mm) | the hold out of reach (22.0 mm) | no |
| 1.35, 0.60, 0.50 | +x (0) | the hold out of reach (28.4 mm) | the hold out of reach (24.9 mm) | the hold out of reach (22.0 mm) | no |
| 1.35, 0.60, 0.50 | -x (180) | the hold out of reach (28.4 mm) | the hold out of reach (24.9 mm) | the hold out of reach (22.0 mm) | no |
| 1.35, 0.65, 0.50 | +y (90) | the hold out of reach (35.1 mm) | the hold out of reach (33.0 mm) | the hold out of reach (31.0 mm) | no |
| 1.35, 0.65, 0.50 | -y (-90) | the hold out of reach (35.1 mm) | the hold out of reach (33.0 mm) | the hold out of reach (31.0 mm) | no |
| 1.35, 0.65, 0.50 | +x (0) | the hold out of reach (35.1 mm) | the hold out of reach (33.0 mm) | the hold out of reach (31.0 mm) | no |
| 1.35, 0.65, 0.50 | -x (180) | the hold out of reach (35.1 mm) | the hold out of reach (33.0 mm) | the hold out of reach (31.0 mm) | no |
| 1.35, 0.70, 0.50 | +y (90) | the hold out of reach (40.1 mm) | the hold out of reach (39.3 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.70, 0.50 | -y (-90) | the hold out of reach (40.1 mm) | the hold out of reach (39.3 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.70, 0.50 | +x (0) | the hold out of reach (40.1 mm) | the hold out of reach (39.3 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.70, 0.50 | -x (180) | the hold out of reach (40.1 mm) | the hold out of reach (39.3 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.75, 0.50 | +y (90) | the hold out of reach (43.7 mm) | the hold out of reach (44.0 mm) | the hold out of reach (43.6 mm) | no |
| 1.35, 0.75, 0.50 | -y (-90) | the hold out of reach (43.7 mm) | the hold out of reach (44.0 mm) | the hold out of reach (43.6 mm) | no |
| 1.35, 0.75, 0.50 | +x (0) | the hold out of reach (43.7 mm) | the hold out of reach (44.0 mm) | the hold out of reach (43.6 mm) | no |
| 1.35, 0.75, 0.50 | -x (180) | the hold out of reach (43.7 mm) | the hold out of reach (44.0 mm) | the hold out of reach (43.6 mm) | no |
| 1.35, 0.80, 0.50 | +y (90) | the hold out of reach (46.5 mm) | the hold out of reach (47.8 mm) | the hold out of reach (48.7 mm) | no |
| 1.35, 0.80, 0.50 | -y (-90) | the hold out of reach (46.5 mm) | the hold out of reach (47.8 mm) | the hold out of reach (48.7 mm) | no |
| 1.35, 0.80, 0.50 | +x (0) | the hold out of reach (46.5 mm) | the hold out of reach (47.8 mm) | the hold out of reach (48.7 mm) | no |
| 1.35, 0.80, 0.50 | -x (180) | the hold out of reach (46.5 mm) | the hold out of reach (47.8 mm) | the hold out of reach (48.7 mm) | no |
| 1.35, 0.85, 0.50 | +y (90) | the hold out of reach (49.9 mm) | the hold out of reach (53.8 mm) | the hold out of reach (43.0 mm) | no |
| 1.35, 0.85, 0.50 | -y (-90) | the hold out of reach (49.9 mm) | the hold out of reach (53.8 mm) | the hold out of reach (43.0 mm) | no |
| 1.35, 0.85, 0.50 | +x (0) | the hold out of reach (49.9 mm) | the hold out of reach (53.8 mm) | the hold out of reach (43.0 mm) | no |
| 1.35, 0.85, 0.50 | -x (180) | the hold out of reach (49.9 mm) | the hold out of reach (53.8 mm) | the hold out of reach (43.0 mm) | no |
| 1.35, 0.90, 0.50 | +y (90) | the hold out of reach (46.7 mm) | the hold out of reach (39.8 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.90, 0.50 | -y (-90) | the hold out of reach (46.7 mm) | the hold out of reach (39.8 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.90, 0.50 | +x (0) | the hold out of reach (46.7 mm) | the hold out of reach (39.8 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.90, 0.50 | -x (180) | the hold out of reach (46.7 mm) | the hold out of reach (39.8 mm) | the hold out of reach (38.1 mm) | no |
| 1.35, 0.95, 0.50 | +y (90) | the hold out of reach (44.7 mm) | the hold out of reach (49.7 mm) | the hold out of reach (56.6 mm) | no |
| 1.35, 0.95, 0.50 | -y (-90) | the hold out of reach (44.7 mm) | the hold out of reach (49.7 mm) | the hold out of reach (56.6 mm) | no |
| 1.35, 0.95, 0.50 | +x (0) | the hold out of reach (44.7 mm) | the hold out of reach (49.7 mm) | the hold out of reach (56.6 mm) | no |
| 1.35, 0.95, 0.50 | -x (180) | the hold out of reach (44.7 mm) | the hold out of reach (49.7 mm) | the hold out of reach (56.6 mm) | no |
| 1.40, 0.40, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 12.51 mm), 0.300/0.230, 0.065, 0.454, 0.043 FAILS reach+margin | 1.1 deg (arm4) (wrist 4.18 mm), 0.289/0.211, 0.052, 0.449, 0.031 FAILS reach+margin | 3.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.009 FAILS margin | no |
| 1.40, 0.40, 0.50 | -y (-90) | -73.7 deg (arm1) (wrist 12.51 mm), 0.300/0.230, 0.065, 0.454, 0.043 FAILS reach+margin | -73.7 deg (arm1) (wrist 4.18 mm), 0.289/0.211, 0.052, 0.449, 0.031 FAILS reach+margin | -73.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.009 FAILS margin | no |
| 1.40, 0.40, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 12.51 mm), 0.300/0.230, 0.065, 0.454, 0.043 FAILS reach+margin | 1.1 deg (arm4) (wrist 4.18 mm), 0.289/0.211, 0.052, 0.449, 0.031 FAILS reach+margin | 3.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.009 FAILS margin | no |
| 1.40, 0.40, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 12.51 mm), 0.300/0.230, 0.065, 0.454, 0.043 FAILS reach+margin | 1.1 deg (arm4) (wrist 4.18 mm), 0.289/0.211, 0.052, 0.449, 0.031 FAILS reach+margin | 3.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.009 FAILS margin | no |
| 1.40, 0.45, 0.50 | +y (90) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 11.31 mm), 0.289/0.211, 0.052, 0.449, 0.079 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.06 mm), 0.284/0.200, 0.047, 0.445, 0.072 FAILS reach+margin | no |
| 1.40, 0.45, 0.50 | -y (-90) | the hold out of reach (0.9 mm) | -81.0 deg (arm1) (wrist 11.31 mm), 0.289/0.211, 0.052, 0.449, 0.079 FAILS reach+margin | -81.0 deg (arm1) (wrist 6.06 mm), 0.284/0.200, 0.047, 0.445, 0.072 FAILS reach+margin | no |
| 1.40, 0.45, 0.50 | +x (0) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 11.31 mm), 0.289/0.211, 0.052, 0.449, 0.079 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.06 mm), 0.284/0.200, 0.047, 0.445, 0.072 FAILS reach+margin | no |
| 1.40, 0.45, 0.50 | -x (180) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 11.31 mm), 0.289/0.211, 0.052, 0.449, 0.079 FAILS reach+margin | 1.1 deg (arm4) (wrist 6.06 mm), 0.284/0.200, 0.047, 0.445, 0.072 FAILS reach+margin | no |
| 1.40, 0.50, 0.50 | +y (90) | the hold out of reach (9.2 mm) | the hold out of reach (3.6 mm) | 1.1 deg (arm4) (wrist 13.43 mm), 0.284/0.200, 0.047, 0.437, 0.098 FAILS reach+margin | no |
| 1.40, 0.50, 0.50 | -y (-90) | the hold out of reach (9.2 mm) | the hold out of reach (3.6 mm) | -88.6 deg (arm1) (wrist 13.43 mm), 0.284/0.200, 0.047, 0.437, 0.098 FAILS reach+margin | no |
| 1.40, 0.50, 0.50 | +x (0) | the hold out of reach (9.2 mm) | the hold out of reach (3.6 mm) | 1.1 deg (arm4) (wrist 13.43 mm), 0.284/0.200, 0.047, 0.437, 0.098 FAILS reach+margin | no |
| 1.40, 0.50, 0.50 | -x (180) | the hold out of reach (9.2 mm) | the hold out of reach (3.6 mm) | 1.1 deg (arm4) (wrist 13.43 mm), 0.284/0.200, 0.047, 0.437, 0.098 FAILS reach+margin | no |
| 1.40, 0.55, 0.50 | +y (90) | the hold out of reach (16.9 mm) | the hold out of reach (12.3 mm) | the hold out of reach (8.8 mm) | no |
| 1.40, 0.55, 0.50 | -y (-90) | the hold out of reach (16.9 mm) | the hold out of reach (12.3 mm) | the hold out of reach (8.8 mm) | no |
| 1.40, 0.55, 0.50 | +x (0) | the hold out of reach (16.9 mm) | the hold out of reach (12.3 mm) | the hold out of reach (8.8 mm) | no |
| 1.40, 0.55, 0.50 | -x (180) | the hold out of reach (16.9 mm) | the hold out of reach (12.3 mm) | the hold out of reach (8.8 mm) | no |
| 1.40, 0.60, 0.50 | +y (90) | the hold out of reach (23.8 mm) | the hold out of reach (20.4 mm) | the hold out of reach (17.5 mm) | no |
| 1.40, 0.60, 0.50 | -y (-90) | the hold out of reach (23.8 mm) | the hold out of reach (20.4 mm) | the hold out of reach (17.5 mm) | no |
| 1.40, 0.60, 0.50 | +x (0) | the hold out of reach (23.8 mm) | the hold out of reach (20.4 mm) | the hold out of reach (17.5 mm) | no |
| 1.40, 0.60, 0.50 | -x (180) | the hold out of reach (23.8 mm) | the hold out of reach (20.4 mm) | the hold out of reach (17.5 mm) | no |
| 1.40, 0.65, 0.50 | +y (90) | the hold out of reach (29.8 mm) | the hold out of reach (27.4 mm) | the hold out of reach (25.3 mm) | no |
| 1.40, 0.65, 0.50 | -y (-90) | the hold out of reach (29.8 mm) | the hold out of reach (27.4 mm) | the hold out of reach (25.3 mm) | no |
| 1.40, 0.65, 0.50 | +x (0) | the hold out of reach (29.8 mm) | the hold out of reach (27.4 mm) | the hold out of reach (25.3 mm) | no |
| 1.40, 0.65, 0.50 | -x (180) | the hold out of reach (29.8 mm) | the hold out of reach (27.4 mm) | the hold out of reach (25.3 mm) | no |
| 1.40, 0.70, 0.50 | +y (90) | the hold out of reach (34.7 mm) | the hold out of reach (33.4 mm) | the hold out of reach (32.0 mm) | no |
| 1.40, 0.70, 0.50 | -y (-90) | the hold out of reach (34.7 mm) | the hold out of reach (33.4 mm) | the hold out of reach (32.0 mm) | no |
| 1.40, 0.70, 0.50 | +x (0) | the hold out of reach (34.7 mm) | the hold out of reach (33.4 mm) | the hold out of reach (32.0 mm) | no |
| 1.40, 0.70, 0.50 | -x (180) | the hold out of reach (34.7 mm) | the hold out of reach (33.4 mm) | the hold out of reach (32.0 mm) | no |
| 1.40, 0.75, 0.50 | +y (90) | the hold out of reach (38.8 mm) | the hold out of reach (38.7 mm) | the hold out of reach (38.7 mm) | no |
| 1.40, 0.75, 0.50 | -y (-90) | the hold out of reach (38.8 mm) | the hold out of reach (38.7 mm) | the hold out of reach (38.7 mm) | no |
| 1.40, 0.75, 0.50 | +x (0) | the hold out of reach (38.8 mm) | the hold out of reach (38.7 mm) | the hold out of reach (38.7 mm) | no |
| 1.40, 0.75, 0.50 | -x (180) | the hold out of reach (38.8 mm) | the hold out of reach (38.7 mm) | the hold out of reach (38.7 mm) | no |
| 1.40, 0.80, 0.50 | +y (90) | the hold out of reach (43.7 mm) | the hold out of reach (43.2 mm) | the hold out of reach (31.8 mm) | no |
| 1.40, 0.80, 0.50 | -y (-90) | the hold out of reach (43.7 mm) | the hold out of reach (43.2 mm) | the hold out of reach (31.8 mm) | no |
| 1.40, 0.80, 0.50 | +x (0) | the hold out of reach (43.7 mm) | the hold out of reach (43.2 mm) | the hold out of reach (31.8 mm) | no |
| 1.40, 0.80, 0.50 | -x (180) | the hold out of reach (43.7 mm) | the hold out of reach (43.2 mm) | the hold out of reach (31.8 mm) | no |
| 1.40, 0.85, 0.50 | +y (90) | the hold out of reach (39.0 mm) | the hold out of reach (30.9 mm) | the hold out of reach (29.4 mm) | no |
| 1.40, 0.85, 0.50 | -y (-90) | the hold out of reach (39.0 mm) | the hold out of reach (30.9 mm) | the hold out of reach (29.4 mm) | no |
| 1.40, 0.85, 0.50 | +x (0) | the hold out of reach (39.0 mm) | the hold out of reach (30.9 mm) | the hold out of reach (29.4 mm) | no |
| 1.40, 0.85, 0.50 | -x (180) | the hold out of reach (39.0 mm) | the hold out of reach (30.9 mm) | the hold out of reach (29.4 mm) | no |
| 1.40, 0.90, 0.50 | +y (90) | the hold out of reach (36.4 mm) | the hold out of reach (41.2 mm) | the hold out of reach (47.6 mm) | no |
| 1.40, 0.90, 0.50 | -y (-90) | the hold out of reach (36.4 mm) | the hold out of reach (41.2 mm) | the hold out of reach (47.6 mm) | no |
| 1.40, 0.90, 0.50 | +x (0) | the hold out of reach (36.4 mm) | the hold out of reach (41.2 mm) | the hold out of reach (47.6 mm) | no |
| 1.40, 0.90, 0.50 | -x (180) | the hold out of reach (36.4 mm) | the hold out of reach (41.2 mm) | the hold out of reach (47.6 mm) | no |
| 1.40, 0.95, 0.50 | +y (90) | the hold out of reach (51.7 mm) | the hold out of reach (59.3 mm) | the hold out of reach (67.2 mm) | no |
| 1.40, 0.95, 0.50 | -y (-90) | the hold out of reach (51.7 mm) | the hold out of reach (59.3 mm) | the hold out of reach (67.2 mm) | no |
| 1.40, 0.95, 0.50 | +x (0) | the hold out of reach (51.7 mm) | the hold out of reach (59.3 mm) | the hold out of reach (67.2 mm) | no |
| 1.40, 0.95, 0.50 | -x (180) | the hold out of reach (51.7 mm) | the hold out of reach (59.3 mm) | the hold out of reach (67.2 mm) | no |
| 1.45, 0.35, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 3.91 mm), 0.300/0.230, 0.065, 0.454, 0.047 FAILS reach+margin | 8.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.034 FAILS margin | 14.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.004 | no |
| 1.45, 0.35, 0.50 | -y (-90) | -69.4 deg (arm1) (wrist 3.91 mm), 0.300/0.230, 0.065, 0.454, 0.047 FAILS reach+margin | -69.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.034 FAILS margin | -69.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.004 FAILS margin | no |
| 1.45, 0.35, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 3.91 mm), 0.300/0.230, 0.065, 0.454, 0.047 FAILS reach+margin | 8.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.034 FAILS margin | 14.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.004 | no |
| 1.45, 0.35, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 3.91 mm), 0.300/0.230, 0.065, 0.454, 0.047 FAILS reach+margin | 8.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.034 FAILS margin | 14.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.004 | no |
| 1.45, 0.40, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 9.94 mm), 0.300/0.230, 0.065, 0.454, 0.095 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.26 mm), 0.289/0.211, 0.052, 0.449, 0.090 FAILS reach+margin | 6.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.083 FAILS margin | no |
| 1.45, 0.40, 0.50 | -y (-90) | -75.5 deg (arm1) (wrist 9.94 mm), 0.300/0.230, 0.065, 0.454, 0.095 FAILS reach+margin | -75.5 deg (arm1) (wrist 0.26 mm), 0.289/0.211, 0.052, 0.449, 0.090 FAILS reach+margin | -75.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.083 FAILS margin | no |
| 1.45, 0.40, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 9.94 mm), 0.300/0.230, 0.065, 0.454, 0.095 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.26 mm), 0.289/0.211, 0.052, 0.449, 0.090 FAILS reach+margin | 6.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.083 FAILS margin | no |
| 1.45, 0.40, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 9.94 mm), 0.300/0.230, 0.065, 0.454, 0.095 FAILS reach+margin | 1.1 deg (arm4) (wrist 0.26 mm), 0.289/0.211, 0.052, 0.449, 0.090 FAILS reach+margin | 6.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.083 FAILS margin | no |
| 1.45, 0.45, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 15.47 mm), 0.300/0.230, 0.065, 0.454, 0.122 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.60 mm), 0.289/0.211, 0.052, 0.449, 0.119 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.98 mm), 0.283/0.200, 0.047, 0.445, 0.114 FAILS reach+margin | no |
| 1.45, 0.45, 0.50 | -y (-90) | -82.0 deg (arm1) (wrist 15.47 mm), 0.300/0.230, 0.065, 0.454, 0.122 FAILS reach+margin | -82.0 deg (arm1) (wrist 7.60 mm), 0.289/0.211, 0.052, 0.449, 0.119 FAILS reach+margin | -82.0 deg (arm1) (wrist 2.98 mm), 0.283/0.200, 0.047, 0.445, 0.114 FAILS reach+margin | no |
| 1.45, 0.45, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 15.47 mm), 0.300/0.230, 0.065, 0.454, 0.122 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.60 mm), 0.289/0.211, 0.052, 0.449, 0.119 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.98 mm), 0.283/0.200, 0.047, 0.445, 0.114 FAILS reach+margin | no |
| 1.45, 0.45, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 15.47 mm), 0.300/0.230, 0.065, 0.454, 0.122 FAILS reach+margin | 1.1 deg (arm4) (wrist 7.60 mm), 0.289/0.211, 0.052, 0.449, 0.119 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.98 mm), 0.283/0.200, 0.047, 0.445, 0.114 FAILS reach+margin | no |
| 1.45, 0.50, 0.50 | +y (90) | the hold out of reach (6.2 mm) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 10.10 mm), 0.283/0.200, 0.047, 0.441, 0.134 FAILS reach+margin | no |
| 1.45, 0.50, 0.50 | -y (-90) | the hold out of reach (6.2 mm) | the hold out of reach (0.9 mm) | -88.8 deg (arm1) (wrist 10.10 mm), 0.283/0.200, 0.047, 0.441, 0.134 FAILS reach+margin | no |
| 1.45, 0.50, 0.50 | +x (0) | the hold out of reach (6.2 mm) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 10.10 mm), 0.283/0.200, 0.047, 0.441, 0.134 FAILS reach+margin | no |
| 1.45, 0.50, 0.50 | -x (180) | the hold out of reach (6.2 mm) | the hold out of reach (0.9 mm) | 1.1 deg (arm4) (wrist 10.10 mm), 0.283/0.200, 0.047, 0.441, 0.134 FAILS reach+margin | no |
| 1.45, 0.55, 0.50 | +y (90) | the hold out of reach (13.3 mm) | the hold out of reach (8.8 mm) | the hold out of reach (5.3 mm) | no |
| 1.45, 0.55, 0.50 | -y (-90) | the hold out of reach (13.3 mm) | the hold out of reach (8.8 mm) | the hold out of reach (5.3 mm) | no |
| 1.45, 0.55, 0.50 | +x (0) | the hold out of reach (13.3 mm) | the hold out of reach (8.8 mm) | the hold out of reach (5.3 mm) | no |
| 1.45, 0.55, 0.50 | -x (180) | the hold out of reach (13.3 mm) | the hold out of reach (8.8 mm) | the hold out of reach (5.3 mm) | no |
| 1.45, 0.60, 0.50 | +y (90) | the hold out of reach (19.7 mm) | the hold out of reach (16.1 mm) | the hold out of reach (13.2 mm) | no |
| 1.45, 0.60, 0.50 | -y (-90) | the hold out of reach (19.7 mm) | the hold out of reach (16.1 mm) | the hold out of reach (13.2 mm) | no |
| 1.45, 0.60, 0.50 | +x (0) | the hold out of reach (19.7 mm) | the hold out of reach (16.1 mm) | the hold out of reach (13.2 mm) | no |
| 1.45, 0.60, 0.50 | -x (180) | the hold out of reach (19.7 mm) | the hold out of reach (16.1 mm) | the hold out of reach (13.2 mm) | no |
| 1.45, 0.65, 0.50 | +y (90) | the hold out of reach (25.4 mm) | the hold out of reach (22.8 mm) | the hold out of reach (20.6 mm) | no |
| 1.45, 0.65, 0.50 | -y (-90) | the hold out of reach (25.4 mm) | the hold out of reach (22.8 mm) | the hold out of reach (20.6 mm) | no |
| 1.45, 0.65, 0.50 | +x (0) | the hold out of reach (25.4 mm) | the hold out of reach (22.8 mm) | the hold out of reach (20.6 mm) | no |
| 1.45, 0.65, 0.50 | -x (180) | the hold out of reach (25.4 mm) | the hold out of reach (22.8 mm) | the hold out of reach (20.6 mm) | no |
| 1.45, 0.70, 0.50 | +y (90) | the hold out of reach (30.7 mm) | the hold out of reach (29.5 mm) | the hold out of reach (29.8 mm) | no |
| 1.45, 0.70, 0.50 | -y (-90) | the hold out of reach (30.7 mm) | the hold out of reach (29.5 mm) | the hold out of reach (29.8 mm) | no |
| 1.45, 0.70, 0.50 | +x (0) | the hold out of reach (30.7 mm) | the hold out of reach (29.5 mm) | the hold out of reach (29.8 mm) | no |
| 1.45, 0.70, 0.50 | -x (180) | the hold out of reach (30.7 mm) | the hold out of reach (29.5 mm) | the hold out of reach (29.8 mm) | no |
| 1.45, 0.75, 0.50 | +y (90) | the hold out of reach (38.4 mm) | the hold out of reach (25.5 mm) | the hold out of reach (15.8 mm) | no |
| 1.45, 0.75, 0.50 | -y (-90) | the hold out of reach (38.4 mm) | the hold out of reach (25.5 mm) | the hold out of reach (15.8 mm) | no |
| 1.45, 0.75, 0.50 | +x (0) | the hold out of reach (38.4 mm) | the hold out of reach (25.5 mm) | the hold out of reach (15.8 mm) | no |
| 1.45, 0.75, 0.50 | -x (180) | the hold out of reach (38.4 mm) | the hold out of reach (25.5 mm) | the hold out of reach (15.8 mm) | no |
| 1.45, 0.80, 0.50 | +y (90) | the hold out of reach (26.1 mm) | the hold out of reach (21.3 mm) | the hold out of reach (25.2 mm) | no |
| 1.45, 0.80, 0.50 | -y (-90) | the hold out of reach (26.1 mm) | the hold out of reach (21.3 mm) | the hold out of reach (25.2 mm) | no |
| 1.45, 0.80, 0.50 | +x (0) | the hold out of reach (26.1 mm) | the hold out of reach (21.3 mm) | the hold out of reach (25.2 mm) | no |
| 1.45, 0.80, 0.50 | -x (180) | the hold out of reach (26.1 mm) | the hold out of reach (21.3 mm) | the hold out of reach (25.2 mm) | no |
| 1.45, 0.85, 0.50 | +y (90) | the hold out of reach (30.7 mm) | the hold out of reach (35.0 mm) | the hold out of reach (39.5 mm) | no |
| 1.45, 0.85, 0.50 | -y (-90) | the hold out of reach (30.7 mm) | the hold out of reach (35.0 mm) | the hold out of reach (39.5 mm) | no |
| 1.45, 0.85, 0.50 | +x (0) | the hold out of reach (30.7 mm) | the hold out of reach (35.0 mm) | the hold out of reach (39.5 mm) | no |
| 1.45, 0.85, 0.50 | -x (180) | the hold out of reach (30.7 mm) | the hold out of reach (35.0 mm) | the hold out of reach (39.5 mm) | no |
| 1.45, 0.90, 0.50 | +y (90) | the hold out of reach (44.5 mm) | the hold out of reach (53.2 mm) | the hold out of reach (61.9 mm) | no |
| 1.45, 0.90, 0.50 | -y (-90) | the hold out of reach (44.5 mm) | the hold out of reach (53.2 mm) | the hold out of reach (61.9 mm) | no |
| 1.45, 0.90, 0.50 | +x (0) | the hold out of reach (44.5 mm) | the hold out of reach (53.2 mm) | the hold out of reach (61.9 mm) | no |
| 1.45, 0.90, 0.50 | -x (180) | the hold out of reach (44.5 mm) | the hold out of reach (53.2 mm) | the hold out of reach (61.9 mm) | no |
| 1.50, 0.30, 0.50 | +y (90) | 4.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.027 FAILS margin | 13.8 deg (arm3) (wrist 0.21 mm), 0.289/0.211, 0.052, 0.449, -0.012 FAILS reach+elbow | 13.8 deg (arm3) (wrist 9.82 mm), 0.283/0.202, 0.055, 0.445, -0.012 FAILS reach+elbow | no |
| 1.50, 0.30, 0.50 | -y (-90) | -66.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.027 FAILS margin | -66.1 deg (arm1) (wrist 0.21 mm), 0.289/0.211, 0.052, 0.449, -0.012 FAILS reach+margin+elbow | -66.1 deg (arm1) (wrist 9.82 mm), 0.283/0.202, 0.055, 0.445, -0.012 FAILS reach+margin+elbow | no |
| 1.50, 0.30, 0.50 | +x (0) | 4.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.027 FAILS margin | 13.8 deg (arm3) (wrist 0.21 mm), 0.289/0.211, 0.052, 0.449, -0.012 FAILS reach+elbow | 13.8 deg (arm3) (wrist 9.82 mm), 0.283/0.202, 0.055, 0.445, -0.012 FAILS reach+elbow | no |
| 1.50, 0.30, 0.50 | -x (180) | 4.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.027 FAILS margin | 13.8 deg (arm3) (wrist 0.21 mm), 0.289/0.211, 0.052, 0.449, -0.012 FAILS reach+elbow | 13.8 deg (arm3) (wrist 9.82 mm), 0.283/0.202, 0.055, 0.445, -0.012 FAILS reach+elbow | no |
| 1.50, 0.35, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 2.09 mm), 0.300/0.230, 0.065, 0.454, 0.092 FAILS reach+margin | 10.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.086 | 18.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.078 | no |
| 1.50, 0.35, 0.50 | -y (-90) | -71.4 deg (arm1) (wrist 2.09 mm), 0.300/0.230, 0.065, 0.454, 0.092 FAILS reach+margin | -71.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.086 FAILS margin | -71.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.078 FAILS margin | no |
| 1.50, 0.35, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 2.09 mm), 0.300/0.230, 0.065, 0.454, 0.092 FAILS reach+margin | 10.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.086 | 18.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.078 | no |
| 1.50, 0.35, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 2.09 mm), 0.300/0.230, 0.065, 0.454, 0.092 FAILS reach+margin | 10.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.086 | 18.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.078 | no |
| 1.50, 0.40, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 8.15 mm), 0.300/0.230, 0.065, 0.454, 0.126 FAILS reach+margin | 6.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.118 FAILS margin | 11.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 | no |
| 1.50, 0.40, 0.50 | -y (-90) | -77.0 deg (arm1) (wrist 8.15 mm), 0.300/0.230, 0.065, 0.454, 0.126 FAILS reach+margin | -77.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.118 FAILS margin | -77.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.110 FAILS margin | no |
| 1.50, 0.40, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 8.15 mm), 0.300/0.230, 0.065, 0.454, 0.126 FAILS reach+margin | 6.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.118 FAILS margin | 11.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 | no |
| 1.50, 0.40, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 8.15 mm), 0.300/0.230, 0.065, 0.454, 0.126 FAILS reach+margin | 6.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.118 FAILS margin | 11.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 | no |
| 1.50, 0.45, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 13.46 mm), 0.300/0.230, 0.065, 0.454, 0.125 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.50 mm), 0.289/0.211, 0.052, 0.449, 0.118 FAILS reach+margin | 3.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 FAILS margin | no |
| 1.50, 0.45, 0.50 | -y (-90) | -82.9 deg (arm1) (wrist 13.46 mm), 0.300/0.230, 0.065, 0.454, 0.125 FAILS reach+margin | -82.9 deg (arm1) (wrist 2.50 mm), 0.289/0.211, 0.052, 0.449, 0.118 FAILS reach+margin | -82.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.110 FAILS margin | no |
| 1.50, 0.45, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 13.46 mm), 0.300/0.230, 0.065, 0.454, 0.125 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.50 mm), 0.289/0.211, 0.052, 0.449, 0.118 FAILS reach+margin | 3.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 FAILS margin | no |
| 1.50, 0.45, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 13.46 mm), 0.300/0.230, 0.065, 0.454, 0.125 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.50 mm), 0.289/0.211, 0.052, 0.449, 0.118 FAILS reach+margin | 3.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.110 FAILS margin | no |
| 1.50, 0.50, 0.50 | +y (90) | the hold out of reach (1.8 mm) | 1.1 deg (arm4) (wrist 9.37 mm), 0.289/0.211, 0.052, 0.449, 0.109 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.101 FAILS reach+margin | no |
| 1.50, 0.50, 0.50 | -y (-90) | the hold out of reach (1.8 mm) | -88.9 deg (arm1) (wrist 9.37 mm), 0.289/0.211, 0.052, 0.449, 0.109 FAILS reach+margin | -88.9 deg (arm1) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.101 FAILS reach+margin | no |
| 1.50, 0.50, 0.50 | +x (0) | the hold out of reach (1.8 mm) | 1.1 deg (arm1) (wrist 9.37 mm), 0.289/0.211, 0.052, 0.449, 0.109 FAILS reach+margin | 1.1 deg (arm1) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.101 FAILS reach+margin | no |
| 1.50, 0.50, 0.50 | -x (180) | the hold out of reach (1.8 mm) | 1.1 deg (arm4) (wrist 9.37 mm), 0.289/0.211, 0.052, 0.449, 0.109 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.101 FAILS reach+margin | no |
| 1.50, 0.55, 0.50 | +y (90) | the hold out of reach (8.9 mm) | the hold out of reach (4.1 mm) | 1.1 deg (arm4) (wrist 12.21 mm), 0.283/0.200, 0.047, 0.437, 0.082 FAILS reach+margin | no |
| 1.50, 0.55, 0.50 | -y (-90) | the hold out of reach (8.9 mm) | the hold out of reach (4.1 mm) | -94.9 deg (arm1) (wrist 12.21 mm), 0.283/0.200, 0.047, 0.437, 0.082 FAILS reach+margin | no |
| 1.50, 0.55, 0.50 | +x (0) | the hold out of reach (8.9 mm) | the hold out of reach (4.1 mm) | -4.9 deg (arm1) (wrist 12.21 mm), 0.283/0.200, 0.047, 0.437, 0.082 FAILS reach+margin | no |
| 1.50, 0.55, 0.50 | -x (180) | the hold out of reach (8.9 mm) | the hold out of reach (4.1 mm) | 1.1 deg (arm4) (wrist 12.21 mm), 0.283/0.200, 0.047, 0.437, 0.082 FAILS reach+margin | no |
| 1.50, 0.60, 0.50 | +y (90) | the hold out of reach (15.5 mm) | the hold out of reach (11.6 mm) | the hold out of reach (8.0 mm) | no |
| 1.50, 0.60, 0.50 | -y (-90) | the hold out of reach (15.5 mm) | the hold out of reach (11.6 mm) | the hold out of reach (8.0 mm) | no |
| 1.50, 0.60, 0.50 | +x (0) | the hold out of reach (15.5 mm) | the hold out of reach (11.6 mm) | the hold out of reach (8.0 mm) | no |
| 1.50, 0.60, 0.50 | -x (180) | the hold out of reach (15.5 mm) | the hold out of reach (11.6 mm) | the hold out of reach (8.0 mm) | no |
| 1.50, 0.65, 0.50 | +y (90) | the hold out of reach (22.6 mm) | the hold out of reach (9.7 mm) | the hold out of reach (0.7 mm) | no |
| 1.50, 0.65, 0.50 | -y (-90) | the hold out of reach (22.6 mm) | the hold out of reach (9.7 mm) | the hold out of reach (0.7 mm) | no |
| 1.50, 0.65, 0.50 | +x (0) | the hold out of reach (22.6 mm) | the hold out of reach (9.7 mm) | the hold out of reach (0.7 mm) | no |
| 1.50, 0.65, 0.50 | -x (180) | the hold out of reach (22.6 mm) | the hold out of reach (9.7 mm) | the hold out of reach (0.7 mm) | no |
| 1.50, 0.70, 0.50 | +y (90) | the hold out of reach (14.6 mm) | the hold out of reach (8.1 mm) | the hold out of reach (13.5 mm) | no |
| 1.50, 0.70, 0.50 | -y (-90) | the hold out of reach (14.6 mm) | the hold out of reach (8.1 mm) | the hold out of reach (13.5 mm) | no |
| 1.50, 0.70, 0.50 | +x (0) | the hold out of reach (14.6 mm) | the hold out of reach (8.1 mm) | the hold out of reach (13.5 mm) | no |
| 1.50, 0.70, 0.50 | -x (180) | the hold out of reach (14.6 mm) | the hold out of reach (8.1 mm) | the hold out of reach (13.5 mm) | no |
| 1.50, 0.75, 0.50 | +y (90) | the hold out of reach (15.8 mm) | the hold out of reach (23.4 mm) | the hold out of reach (28.9 mm) | no |
| 1.50, 0.75, 0.50 | -y (-90) | the hold out of reach (15.8 mm) | the hold out of reach (23.4 mm) | the hold out of reach (28.9 mm) | no |
| 1.50, 0.75, 0.50 | +x (0) | the hold out of reach (15.8 mm) | the hold out of reach (23.4 mm) | the hold out of reach (28.9 mm) | no |
| 1.50, 0.75, 0.50 | -x (180) | the hold out of reach (15.8 mm) | the hold out of reach (23.4 mm) | the hold out of reach (28.9 mm) | no |
| 1.50, 0.80, 0.50 | +y (90) | the hold out of reach (33.9 mm) | the hold out of reach (40.2 mm) | the hold out of reach (47.8 mm) | no |
| 1.50, 0.80, 0.50 | -y (-90) | the hold out of reach (33.9 mm) | the hold out of reach (40.2 mm) | the hold out of reach (47.8 mm) | no |
| 1.50, 0.80, 0.50 | +x (0) | the hold out of reach (33.9 mm) | the hold out of reach (40.2 mm) | the hold out of reach (47.8 mm) | no |
| 1.50, 0.80, 0.50 | -x (180) | the hold out of reach (33.9 mm) | the hold out of reach (40.2 mm) | the hold out of reach (47.8 mm) | no |
| 1.50, 0.85, 0.50 | +y (90) | the hold out of reach (43.5 mm) | the hold out of reach (54.3 mm) | the hold out of reach (64.1 mm) | no |
| 1.50, 0.85, 0.50 | -y (-90) | the hold out of reach (43.5 mm) | the hold out of reach (54.3 mm) | the hold out of reach (64.1 mm) | no |
| 1.50, 0.85, 0.50 | +x (0) | the hold out of reach (43.5 mm) | the hold out of reach (54.3 mm) | the hold out of reach (64.1 mm) | no |
| 1.50, 0.85, 0.50 | -x (180) | the hold out of reach (43.5 mm) | the hold out of reach (54.3 mm) | the hold out of reach (64.1 mm) | no |
| 1.55, 0.30, 0.50 | +y (90) | 6.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 15.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.012 | the hold out of reach (8.7 mm) | no |
| 1.55, 0.30, 0.50 | -y (-90) | -68.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | -68.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.012 FAILS margin | the hold out of reach (8.7 mm) | no |
| 1.55, 0.30, 0.50 | +x (0) | 6.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 15.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.012 | the hold out of reach (8.7 mm) | no |
| 1.55, 0.30, 0.50 | -x (180) | 6.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 15.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.012 | the hold out of reach (8.7 mm) | no |
| 1.55, 0.35, 0.50 | +y (90) | 1.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | 11.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 19.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.027 | no |
| 1.55, 0.35, 0.50 | -y (-90) | -73.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | -73.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.052 FAILS margin | -73.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.027 FAILS margin | no |
| 1.55, 0.35, 0.50 | +x (0) | 1.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | 11.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 16.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.027 | no |
| 1.55, 0.35, 0.50 | -x (180) | 1.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | 11.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 19.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.027 | no |
| 1.55, 0.40, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 6.91 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 8.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.065 FAILS margin | 16.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.048 | no |
| 1.55, 0.40, 0.50 | -y (-90) | -78.2 deg (arm1) (wrist 6.91 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | -78.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.065 FAILS margin | -78.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.048 FAILS margin | no |
| 1.55, 0.40, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 6.91 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 8.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.065 FAILS margin | 11.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.048 | no |
| 1.55, 0.40, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 6.91 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 8.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.065 FAILS margin | 16.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.048 | no |
| 1.55, 0.45, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 11.43 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 4.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.066 FAILS margin | 11.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.55, 0.45, 0.50 | -y (-90) | -83.5 deg (arm1) (wrist 11.43 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | -83.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.066 FAILS margin | -83.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.55, 0.45, 0.50 | +x (0) | 1.1 deg (arm4) (wrist 11.43 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 4.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.066 FAILS margin | 6.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.55, 0.45, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 11.43 mm), 0.300/0.230, 0.065, 0.454, 0.079 FAILS reach+margin | 4.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.066 FAILS margin | 11.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.55, 0.50, 0.50 | +y (90) | 1.1 deg (arm4) (wrist 17.13 mm), 0.301/0.230, 0.065, 0.454, 0.069 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.056 FAILS reach+margin | 3.6 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.041 FAILS margin | no |
| 1.55, 0.50, 0.50 | -y (-90) | -89.0 deg (arm1) (wrist 17.13 mm), 0.301/0.230, 0.065, 0.454, 0.069 FAILS reach+margin | -89.0 deg (arm1) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.056 FAILS reach+margin | -89.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.041 FAILS margin | no |
| 1.55, 0.50, 0.50 | +x (0) | 1.0 deg (arm1) (wrist 17.13 mm), 0.301/0.230, 0.065, 0.454, 0.069 FAILS reach+margin | 1.0 deg (arm1) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.056 FAILS reach+margin | 1.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.041 FAILS margin | no |
| 1.55, 0.50, 0.50 | -x (180) | 1.1 deg (arm4) (wrist 17.13 mm), 0.301/0.230, 0.065, 0.454, 0.069 FAILS reach+margin | 1.1 deg (arm4) (wrist 2.63 mm), 0.289/0.211, 0.052, 0.449, 0.056 FAILS reach+margin | 3.6 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.041 FAILS margin | no |
| 1.55, 0.55, 0.50 | +y (90) | the hold out of reach (0.4 mm) | 1.1 deg (arm4) (wrist 10.01 mm), 0.289/0.211, 0.052, 0.449, 0.030 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.007 FAILS reach+margin | no |
| 1.55, 0.55, 0.50 | -y (-90) | the hold out of reach (0.4 mm) | -94.5 deg (arm1) (wrist 10.01 mm), 0.289/0.211, 0.052, 0.449, 0.030 FAILS reach+margin | -94.5 deg (arm1) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.007 FAILS reach+margin | no |
| 1.55, 0.55, 0.50 | +x (0) | the hold out of reach (0.4 mm) | -4.5 deg (arm1) (wrist 10.01 mm), 0.289/0.211, 0.052, 0.449, 0.030 FAILS reach+margin | -4.5 deg (arm1) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.007 FAILS reach+margin | no |
| 1.55, 0.55, 0.50 | -x (180) | the hold out of reach (0.4 mm) | 1.1 deg (arm4) (wrist 10.01 mm), 0.289/0.211, 0.052, 0.449, 0.030 FAILS reach+margin | 1.1 deg (arm4) (wrist 5.63 mm), 0.283/0.200, 0.047, 0.445, 0.007 FAILS reach+margin | no |
| 1.55, 0.60, 0.50 | +y (90) | the hold out of reach (1.8 mm) | the hold out of reach (2.9 mm) | the hold out of reach (7.8 mm) | no |
| 1.55, 0.60, 0.50 | -y (-90) | the hold out of reach (1.8 mm) | the hold out of reach (2.9 mm) | the hold out of reach (7.8 mm) | no |
| 1.55, 0.60, 0.50 | +x (0) | the hold out of reach (1.8 mm) | the hold out of reach (2.9 mm) | the hold out of reach (7.8 mm) | no |
| 1.55, 0.60, 0.50 | -x (180) | the hold out of reach (1.8 mm) | the hold out of reach (2.9 mm) | the hold out of reach (7.8 mm) | no |
| 1.55, 0.65, 0.50 | +y (90) | the hold out of reach (10.6 mm) | the hold out of reach (15.4 mm) | the hold out of reach (20.3 mm) | no |
| 1.55, 0.65, 0.50 | -y (-90) | the hold out of reach (10.6 mm) | the hold out of reach (15.4 mm) | the hold out of reach (20.3 mm) | no |
| 1.55, 0.65, 0.50 | +x (0) | the hold out of reach (10.6 mm) | the hold out of reach (15.4 mm) | the hold out of reach (20.3 mm) | no |
| 1.55, 0.65, 0.50 | -x (180) | the hold out of reach (10.6 mm) | the hold out of reach (15.4 mm) | the hold out of reach (20.3 mm) | no |
| 1.55, 0.70, 0.50 | +y (90) | the hold out of reach (24.3 mm) | the hold out of reach (29.6 mm) | the hold out of reach (34.5 mm) | no |
| 1.55, 0.70, 0.50 | -y (-90) | the hold out of reach (24.3 mm) | the hold out of reach (29.6 mm) | the hold out of reach (34.5 mm) | no |
| 1.55, 0.70, 0.50 | +x (0) | the hold out of reach (24.3 mm) | the hold out of reach (29.6 mm) | the hold out of reach (34.5 mm) | no |
| 1.55, 0.70, 0.50 | -x (180) | the hold out of reach (24.3 mm) | the hold out of reach (29.6 mm) | the hold out of reach (34.5 mm) | no |
| 1.55, 0.75, 0.50 | +y (90) | the hold out of reach (40.4 mm) | the hold out of reach (45.2 mm) | the hold out of reach (50.2 mm) | no |
| 1.55, 0.75, 0.50 | -y (-90) | the hold out of reach (40.4 mm) | the hold out of reach (45.2 mm) | the hold out of reach (50.2 mm) | no |
| 1.55, 0.75, 0.50 | +x (0) | the hold out of reach (40.4 mm) | the hold out of reach (45.2 mm) | the hold out of reach (50.2 mm) | no |
| 1.55, 0.75, 0.50 | -x (180) | the hold out of reach (40.4 mm) | the hold out of reach (45.2 mm) | the hold out of reach (50.2 mm) | no |
| 1.60, 0.45, 0.50 | +y (90) | the hold out of reach (6.6 mm) | the hold out of reach (15.8 mm) | the hold out of reach (24.8 mm) | no |
| 1.60, 0.45, 0.50 | -y (-90) | the hold out of reach (6.6 mm) | the hold out of reach (15.8 mm) | the hold out of reach (24.8 mm) | no |
| 1.60, 0.45, 0.50 | +x (0) | the hold out of reach (6.6 mm) | the hold out of reach (15.8 mm) | the hold out of reach (24.8 mm) | no |
| 1.60, 0.45, 0.50 | -x (180) | the hold out of reach (6.6 mm) | the hold out of reach (15.8 mm) | the hold out of reach (24.8 mm) | no |
| 1.60, 0.50, 0.50 | +y (90) | the hold out of reach (8.7 mm) | the hold out of reach (16.8 mm) | the hold out of reach (25.0 mm) | no |
| 1.60, 0.50, 0.50 | -y (-90) | the hold out of reach (8.7 mm) | the hold out of reach (16.8 mm) | the hold out of reach (25.0 mm) | no |
| 1.60, 0.50, 0.50 | +x (0) | the hold out of reach (8.7 mm) | the hold out of reach (16.8 mm) | the hold out of reach (25.0 mm) | no |
| 1.60, 0.50, 0.50 | -x (180) | the hold out of reach (8.7 mm) | the hold out of reach (16.8 mm) | the hold out of reach (25.0 mm) | no |
| 1.60, 0.55, 0.50 | +y (90) | the hold out of reach (14.7 mm) | the hold out of reach (22.0 mm) | the hold out of reach (29.6 mm) | no |
| 1.60, 0.55, 0.50 | -y (-90) | the hold out of reach (14.7 mm) | the hold out of reach (22.0 mm) | the hold out of reach (29.6 mm) | no |
| 1.60, 0.55, 0.50 | +x (0) | the hold out of reach (14.7 mm) | the hold out of reach (22.0 mm) | the hold out of reach (29.6 mm) | no |
| 1.60, 0.55, 0.50 | -x (180) | the hold out of reach (14.7 mm) | the hold out of reach (22.0 mm) | the hold out of reach (29.6 mm) | no |
| 1.60, 0.60, 0.50 | +y (90) | the hold out of reach (23.6 mm) | the hold out of reach (30.5 mm) | the hold out of reach (37.5 mm) | no |
| 1.60, 0.60, 0.50 | -y (-90) | the hold out of reach (23.6 mm) | the hold out of reach (30.5 mm) | the hold out of reach (37.5 mm) | no |
| 1.60, 0.60, 0.50 | +x (0) | the hold out of reach (23.6 mm) | the hold out of reach (30.5 mm) | the hold out of reach (37.5 mm) | no |
| 1.60, 0.60, 0.50 | -x (180) | the hold out of reach (23.6 mm) | the hold out of reach (30.5 mm) | the hold out of reach (37.5 mm) | no |
| 1.44, 0.40, 0.40 | +y (90) | 11.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.057 | 13.8 deg (arm3) (wrist 3.90 mm), 0.289/0.212, 0.054, 0.449, -0.007 FAILS reach+elbow | 13.8 deg (arm3) (wrist 21.36 mm), 0.283/0.216, 0.058, 0.445, -0.008 FAILS reach+elbow | no |
| 1.44, 0.40, 0.40 | -y (-90) | -75.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.057 FAILS margin | -75.2 deg (arm1) (wrist 3.90 mm), 0.289/0.212, 0.054, 0.449, -0.007 FAILS reach+margin+elbow | -75.2 deg (arm1) (wrist 21.36 mm), 0.283/0.216, 0.058, 0.445, -0.008 FAILS reach+margin+elbow | no |
| 1.44, 0.40, 0.40 | +x (0) | 11.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.057 | 13.8 deg (arm3) (wrist 3.90 mm), 0.289/0.212, 0.054, 0.449, -0.007 FAILS reach+elbow | 13.8 deg (arm3) (wrist 21.36 mm), 0.283/0.216, 0.058, 0.445, -0.008 FAILS reach+elbow | no |
| 1.44, 0.40, 0.40 | -x (180) | 11.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.057 | 13.8 deg (arm3) (wrist 3.90 mm), 0.289/0.212, 0.054, 0.449, -0.007 FAILS reach+elbow | 13.8 deg (arm3) (wrist 21.36 mm), 0.283/0.216, 0.058, 0.445, -0.008 FAILS reach+elbow | no |
| 1.44, 0.42, 0.40 | +y (90) | 8.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | 16.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.043 | 13.8 deg (arm3) (wrist 9.62 mm), 0.283/0.207, 0.049, 0.445, -0.006 FAILS reach+elbow | no |
| 1.44, 0.42, 0.40 | -y (-90) | -77.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | -77.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.043 FAILS margin | -77.8 deg (arm1) (wrist 9.62 mm), 0.283/0.207, 0.049, 0.445, -0.006 FAILS reach+margin+elbow | no |
| 1.44, 0.42, 0.40 | +x (0) | 8.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | 12.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.043 | 12.2 deg (arm1) (wrist 9.62 mm), 0.283/0.207, 0.049, 0.445, -0.006 FAILS reach+elbow | no |
| 1.44, 0.42, 0.40 | -x (180) | 8.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | 15.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.043 | 13.8 deg (arm3) (wrist 9.62 mm), 0.283/0.207, 0.049, 0.445, -0.006 FAILS reach+elbow | no |
| 1.44, 0.44, 0.40 | +y (90) | 4.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 FAILS margin | 12.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.067 | 18.9 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.019 | no |
| 1.44, 0.44, 0.40 | -y (-90) | -80.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.093 FAILS margin | -80.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.067 FAILS margin | -80.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.019 FAILS margin | no |
| 1.44, 0.44, 0.40 | +x (0) | 4.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 FAILS margin | 9.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.067 FAILS margin | 9.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.019 FAILS margin | no |
| 1.44, 0.44, 0.40 | -x (180) | 4.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 FAILS margin | 12.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.067 | 13.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.019 | no |
| 1.44, 0.46, 0.40 | +y (90) | 1.1 deg (arm4) (wrist 0.66 mm), 0.300/0.230, 0.065, 0.454, 0.105 FAILS reach+margin | 8.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.084 FAILS margin | 14.7 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.054 | no |
| 1.44, 0.46, 0.40 | -y (-90) | -83.2 deg (arm1) (wrist 0.66 mm), 0.300/0.230, 0.065, 0.454, 0.105 FAILS reach+margin | -83.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.084 FAILS margin | -83.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.054 FAILS margin | no |
| 1.44, 0.46, 0.40 | +x (0) | 1.1 deg (arm4) (wrist 0.66 mm), 0.300/0.230, 0.065, 0.454, 0.105 FAILS reach+margin | 6.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.084 FAILS margin | 6.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.054 FAILS margin | no |
| 1.44, 0.46, 0.40 | -x (180) | 1.1 deg (arm4) (wrist 0.66 mm), 0.300/0.230, 0.065, 0.454, 0.105 FAILS reach+margin | 8.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.084 FAILS margin | 11.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.054 | no |
| 1.46, 0.40, 0.40 | +y (90) | 13.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.078 | 21.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.040 | 13.8 deg (arm3) (wrist 12.22 mm), 0.283/0.210, 0.050, 0.445, -0.004 FAILS reach+elbow | no |
| 1.46, 0.40, 0.40 | -y (-90) | -75.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.078 FAILS margin | -75.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.040 FAILS margin | -75.9 deg (arm1) (wrist 12.22 mm), 0.283/0.210, 0.050, 0.445, -0.004 FAILS reach+margin+elbow | no |
| 1.46, 0.40, 0.40 | +x (0) | 13.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.078 | 14.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.040 | 13.8 deg (arm3) (wrist 12.22 mm), 0.283/0.210, 0.050, 0.445, -0.004 FAILS reach+elbow | no |
| 1.46, 0.40, 0.40 | -x (180) | 13.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.078 | 18.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.040 | 13.8 deg (arm3) (wrist 12.22 mm), 0.283/0.210, 0.050, 0.445, -0.004 FAILS reach+elbow | no |
| 1.46, 0.42, 0.40 | +y (90) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.095 FAILS margin | 17.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.068 | 13.8 deg (arm3) (wrist 0.88 mm), 0.283/0.201, 0.047, 0.445, 0.004 FAILS reach | no |
| 1.46, 0.42, 0.40 | -y (-90) | -78.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.095 FAILS margin | -78.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.068 FAILS margin | -78.4 deg (arm1) (wrist 0.88 mm), 0.283/0.201, 0.047, 0.445, 0.004 FAILS reach+margin | no |
| 1.46, 0.42, 0.40 | +x (0) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.095 FAILS margin | 11.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.068 | 11.6 deg (arm1) (wrist 0.88 mm), 0.283/0.201, 0.047, 0.445, 0.004 FAILS reach | no |
| 1.46, 0.42, 0.40 | -x (180) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.095 FAILS margin | 16.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.068 | 13.8 deg (arm3) (wrist 0.88 mm), 0.283/0.201, 0.047, 0.445, 0.004 FAILS reach | no |
| 1.46, 0.44, 0.40 | +y (90) | 6.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.108 FAILS margin | 14.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.086 | 20.3 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.055 | no |
| 1.46, 0.44, 0.40 | -y (-90) | -80.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.108 FAILS margin | -80.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.086 FAILS margin | -80.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 FAILS margin | no |
| 1.46, 0.44, 0.40 | +x (0) | 6.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.108 FAILS margin | 9.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.086 FAILS margin | 9.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 FAILS margin | no |
| 1.46, 0.44, 0.40 | -x (180) | 6.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.108 FAILS margin | 14.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.086 | 15.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.055 | no |
| 1.46, 0.46, 0.40 | +y (90) | 2.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.118 FAILS margin | 10.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.100 | 16.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.076 | no |
| 1.46, 0.46, 0.40 | -y (-90) | -83.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.118 FAILS margin | -83.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.100 FAILS margin | -83.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.076 FAILS margin | no |
| 1.46, 0.46, 0.40 | +x (0) | 2.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.118 FAILS margin | 6.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.100 FAILS margin | 6.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.076 FAILS margin | no |
| 1.46, 0.46, 0.40 | -x (180) | 2.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.118 FAILS margin | 10.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.100 | 13.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.076 | no |
| 1.48, 0.38, 0.40 | +y (90) | 18.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 | 26.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.031 | 13.8 deg (arm3) (wrist 16.08 mm), 0.283/0.213, 0.052, 0.445, -0.003 FAILS reach+elbow | no |
| 1.48, 0.38, 0.40 | -y (-90) | -74.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | -74.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.031 FAILS margin | -74.1 deg (arm1) (wrist 16.08 mm), 0.283/0.213, 0.052, 0.445, -0.003 FAILS reach+margin+elbow | no |
| 1.48, 0.38, 0.40 | +x (0) | 15.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.077 | 15.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.031 | 13.8 deg (arm3) (wrist 16.08 mm), 0.283/0.213, 0.052, 0.445, -0.003 FAILS reach+elbow | no |
| 1.48, 0.38, 0.40 | -x (180) | 18.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 | 21.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.031 | 13.8 deg (arm3) (wrist 16.08 mm), 0.283/0.213, 0.052, 0.445, -0.003 FAILS reach+elbow | no |
| 1.48, 0.40, 0.40 | +y (90) | 15.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.095 | 22.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.065 | 13.8 deg (arm3) (wrist 4.24 mm), 0.283/0.203, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.48, 0.40, 0.40 | -y (-90) | -76.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.095 FAILS margin | -76.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.065 FAILS margin | -76.5 deg (arm1) (wrist 4.24 mm), 0.283/0.203, 0.047, 0.445, 0.001 FAILS reach+margin | no |
| 1.48, 0.40, 0.40 | +x (0) | 13.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.095 | 13.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.065 | 13.5 deg (arm1) (wrist 4.24 mm), 0.283/0.203, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.48, 0.40, 0.40 | -x (180) | 15.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.095 | 19.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.065 | 13.8 deg (arm3) (wrist 4.24 mm), 0.283/0.203, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.48, 0.42, 0.40 | +y (90) | 11.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.109 | 19.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.085 | 25.7 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.48, 0.42, 0.40 | -y (-90) | -78.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.109 FAILS margin | -78.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.085 FAILS margin | -78.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 FAILS margin | no |
| 1.48, 0.42, 0.40 | +x (0) | 11.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.109 | 11.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.085 | 11.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.48, 0.42, 0.40 | -x (180) | 11.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.109 | 18.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.085 | 18.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.48, 0.44, 0.40 | +y (90) | 8.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.117 FAILS margin | 15.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.099 | 22.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.074 | no |
| 1.48, 0.44, 0.40 | -y (-90) | -81.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.117 FAILS margin | -81.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.099 FAILS margin | -81.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.074 FAILS margin | no |
| 1.48, 0.44, 0.40 | +x (0) | 8.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.117 FAILS margin | 8.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.099 FAILS margin | 8.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.074 FAILS margin | no |
| 1.48, 0.44, 0.40 | -x (180) | 8.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.117 FAILS margin | 15.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.099 | 16.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.074 | no |
| 1.48, 0.46, 0.40 | +y (90) | 4.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 12.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.098 | 18.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.079 | no |
| 1.48, 0.46, 0.40 | -y (-90) | -83.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | -83.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.098 FAILS margin | -83.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.079 FAILS margin | no |
| 1.48, 0.46, 0.40 | +x (0) | 4.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 6.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.098 FAILS margin | 6.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.079 FAILS margin | no |
| 1.48, 0.46, 0.40 | -x (180) | 4.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 12.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.098 | 15.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.079 | no |
| 1.50, 0.36, 0.40 | +y (90) | 23.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.072 | 13.8 deg (arm3) (wrist 1.12 mm), 0.289/0.212, 0.052, 0.449, 0.001 FAILS reach | 13.8 deg (arm3) (wrist 21.09 mm), 0.283/0.218, 0.055, 0.445, -0.001 FAILS reach+elbow | no |
| 1.50, 0.36, 0.40 | -y (-90) | -72.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.072 FAILS margin | -72.5 deg (arm1) (wrist 1.12 mm), 0.289/0.212, 0.052, 0.449, 0.001 FAILS reach+margin | -72.5 deg (arm1) (wrist 21.09 mm), 0.283/0.218, 0.055, 0.445, -0.001 FAILS reach+margin+elbow | no |
| 1.50, 0.36, 0.40 | +x (0) | 17.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.072 | 13.8 deg (arm3) (wrist 1.12 mm), 0.289/0.212, 0.052, 0.449, 0.001 FAILS reach | 13.8 deg (arm3) (wrist 21.09 mm), 0.283/0.218, 0.055, 0.445, -0.001 FAILS reach+elbow | no |
| 1.50, 0.36, 0.40 | -x (180) | 23.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.072 | 13.8 deg (arm3) (wrist 1.12 mm), 0.289/0.212, 0.052, 0.449, 0.001 FAILS reach | 13.8 deg (arm3) (wrist 21.09 mm), 0.283/0.218, 0.055, 0.445, -0.001 FAILS reach+elbow | no |
| 1.50, 0.38, 0.40 | +y (90) | 20.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.092 | 28.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 8.77 mm), 0.283/0.207, 0.047, 0.445, 0.003 FAILS reach | no |
| 1.50, 0.38, 0.40 | -y (-90) | -74.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.092 FAILS margin | -74.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.058 FAILS margin | -74.7 deg (arm1) (wrist 8.77 mm), 0.283/0.207, 0.047, 0.445, 0.003 FAILS reach+margin | no |
| 1.50, 0.38, 0.40 | +x (0) | 15.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.092 | 15.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 8.77 mm), 0.283/0.207, 0.047, 0.445, 0.003 FAILS reach | no |
| 1.50, 0.38, 0.40 | -x (180) | 20.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.092 | 22.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 8.77 mm), 0.283/0.207, 0.047, 0.445, 0.003 FAILS reach | no |
| 1.50, 0.42, 0.40 | +y (90) | 14.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 | 21.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.077 | 28.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.50, 0.42, 0.40 | -y (-90) | -79.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | -79.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.077 FAILS margin | -79.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 FAILS margin | no |
| 1.50, 0.42, 0.40 | +x (0) | 10.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 | 10.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.077 | 10.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.50, 0.42, 0.40 | -x (180) | 14.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 | 20.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.077 | 20.0 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.049 | yes |
| 1.50, 0.44, 0.40 | +y (90) | 10.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 | 18.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.078 | 24.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | yes |
| 1.50, 0.44, 0.40 | -y (-90) | -81.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | -81.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.078 FAILS margin | -81.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.44, 0.40 | +x (0) | 8.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.099 FAILS margin | 8.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.078 FAILS margin | 8.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.44, 0.40 | -x (180) | 10.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.099 | 18.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.078 | 18.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 | yes |
| 1.50, 0.46, 0.40 | +y (90) | 6.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 14.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.077 | 20.7 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.50, 0.46, 0.40 | -y (-90) | -84.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | -84.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.077 FAILS margin | -84.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.46, 0.40 | +x (0) | 5.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 5.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.077 FAILS margin | 5.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.50, 0.46, 0.40 | -x (180) | 6.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 14.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.077 | 16.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.52, 0.36, 0.40 | +y (90) | 25.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.066 | 22.5 deg (arm3), 0.289/0.211, 0.052, 0.449, 0.015 | the hold out of reach (14.6 mm) | no |
| 1.52, 0.36, 0.40 | -y (-90) | -73.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.066 FAILS margin | -73.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.015 FAILS margin | the hold out of reach (14.6 mm) | no |
| 1.52, 0.36, 0.40 | +x (0) | 16.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.066 | 16.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.015 | the hold out of reach (14.6 mm) | no |
| 1.52, 0.36, 0.40 | -x (180) | 25.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.066 | 22.5 deg (arm3), 0.289/0.211, 0.052, 0.449, 0.015 | the hold out of reach (14.6 mm) | no |
| 1.52, 0.38, 0.40 | +y (90) | 23.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.071 | 31.0 deg (arm3), 0.289/0.211, 0.052, 0.449, 0.032 | the hold out of reach (10.3 mm) | no |
| 1.52, 0.38, 0.40 | -y (-90) | -75.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.071 FAILS margin | -75.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.032 FAILS margin | the hold out of reach (10.3 mm) | no |
| 1.52, 0.38, 0.40 | +x (0) | 14.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.071 | 14.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.032 | the hold out of reach (10.3 mm) | no |
| 1.52, 0.38, 0.40 | -x (180) | 23.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.071 | 24.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.032 | the hold out of reach (10.3 mm) | no |
| 1.52, 0.40, 0.40 | +y (90) | 20.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.075 | 28.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.041 | the hold out of reach (6.8 mm) | no |
| 1.52, 0.40, 0.40 | -y (-90) | -77.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.075 FAILS margin | -77.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.041 FAILS margin | the hold out of reach (6.8 mm) | no |
| 1.52, 0.40, 0.40 | +x (0) | 12.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.075 | 12.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.041 | the hold out of reach (6.8 mm) | no |
| 1.52, 0.40, 0.40 | -x (180) | 20.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.075 | 23.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.041 | the hold out of reach (6.8 mm) | no |
| 1.52, 0.42, 0.40 | +y (90) | 16.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 | 24.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.046 | the hold out of reach (4.0 mm) | no |
| 1.52, 0.42, 0.40 | -y (-90) | -79.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.077 FAILS margin | -79.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.046 FAILS margin | the hold out of reach (4.0 mm) | no |
| 1.52, 0.42, 0.40 | +x (0) | 10.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.077 | 10.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.046 | the hold out of reach (4.0 mm) | no |
| 1.52, 0.42, 0.40 | -x (180) | 16.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.077 | 21.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.046 | the hold out of reach (4.0 mm) | no |
| 1.52, 0.44, 0.40 | +y (90) | 13.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.078 | 21.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.048 | the hold out of reach (2.2 mm) | no |
| 1.52, 0.44, 0.40 | -y (-90) | -82.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.078 FAILS margin | -82.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.048 FAILS margin | the hold out of reach (2.2 mm) | no |
| 1.52, 0.44, 0.40 | +x (0) | 8.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.078 FAILS margin | 8.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.048 FAILS margin | the hold out of reach (2.2 mm) | no |
| 1.52, 0.44, 0.40 | -x (180) | 13.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.078 | 20.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.048 | the hold out of reach (2.2 mm) | no |
| 1.52, 0.46, 0.40 | +y (90) | 9.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.076 FAILS margin | 17.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.048 | the hold out of reach (1.3 mm) | no |
| 1.52, 0.46, 0.40 | -y (-90) | -84.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.076 FAILS margin | -84.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.048 FAILS margin | the hold out of reach (1.3 mm) | no |
| 1.52, 0.46, 0.40 | +x (0) | 5.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.076 FAILS margin | 5.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.048 FAILS margin | the hold out of reach (1.3 mm) | no |
| 1.52, 0.46, 0.40 | -x (180) | 9.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.076 FAILS margin | 17.6 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.048 | the hold out of reach (1.3 mm) | no |
| 1.54, 0.40, 0.40 | +y (90) | 22.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.043 | the hold out of reach (7.3 mm) | the hold out of reach (22.8 mm) | no |
| 1.54, 0.40, 0.40 | -y (-90) | -78.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.043 FAILS margin | the hold out of reach (7.3 mm) | the hold out of reach (22.8 mm) | no |
| 1.54, 0.40, 0.40 | +x (0) | 12.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.043 | the hold out of reach (7.3 mm) | the hold out of reach (22.8 mm) | no |
| 1.54, 0.40, 0.40 | -x (180) | 22.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.043 | the hold out of reach (7.3 mm) | the hold out of reach (22.8 mm) | no |
| 1.54, 0.42, 0.40 | +y (90) | 20.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 | the hold out of reach (4.8 mm) | the hold out of reach (20.1 mm) | no |
| 1.54, 0.42, 0.40 | -y (-90) | -80.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | the hold out of reach (4.8 mm) | the hold out of reach (20.1 mm) | no |
| 1.54, 0.42, 0.40 | +x (0) | 9.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | the hold out of reach (4.8 mm) | the hold out of reach (20.1 mm) | no |
| 1.54, 0.42, 0.40 | -x (180) | 20.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 | the hold out of reach (4.8 mm) | the hold out of reach (20.1 mm) | no |
| 1.54, 0.44, 0.40 | +y (90) | 17.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.048 | the hold out of reach (3.2 mm) | the hold out of reach (18.1 mm) | no |
| 1.54, 0.44, 0.40 | -y (-90) | -82.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.048 FAILS margin | the hold out of reach (3.2 mm) | the hold out of reach (18.1 mm) | no |
| 1.54, 0.44, 0.40 | +x (0) | 7.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.048 FAILS margin | the hold out of reach (3.2 mm) | the hold out of reach (18.1 mm) | no |
| 1.54, 0.44, 0.40 | -x (180) | 17.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.048 | the hold out of reach (3.2 mm) | the hold out of reach (18.1 mm) | no |
| 1.54, 0.46, 0.40 | +y (90) | 13.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 | the hold out of reach (2.5 mm) | the hold out of reach (17.0 mm) | no |
| 1.54, 0.46, 0.40 | -y (-90) | -84.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | the hold out of reach (2.5 mm) | the hold out of reach (17.0 mm) | no |
| 1.54, 0.46, 0.40 | +x (0) | 5.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | the hold out of reach (2.5 mm) | the hold out of reach (17.0 mm) | no |
| 1.54, 0.46, 0.40 | -x (180) | 13.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 | the hold out of reach (2.5 mm) | the hold out of reach (17.0 mm) | no |
| 1.44, 0.37, 0.45 | +y (90) | 6.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 14.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.010 | 13.8 deg (arm3) (wrist 12.09 mm), 0.283/0.206, 0.055, 0.445, -0.010 FAILS reach+elbow | no |
| 1.44, 0.37, 0.45 | -y (-90) | -71.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | -71.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.010 FAILS margin | -71.4 deg (arm1) (wrist 12.09 mm), 0.283/0.206, 0.055, 0.445, -0.010 FAILS reach+margin+elbow | no |
| 1.44, 0.37, 0.45 | +x (0) | 6.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 14.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.010 | 13.8 deg (arm3) (wrist 12.09 mm), 0.283/0.206, 0.055, 0.445, -0.010 FAILS reach+elbow | no |
| 1.44, 0.37, 0.45 | -x (180) | 6.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.047 FAILS margin | 14.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.010 | 13.8 deg (arm3) (wrist 12.09 mm), 0.283/0.206, 0.055, 0.445, -0.010 FAILS reach+elbow | no |
| 1.44, 0.39, 0.45 | +y (90) | 3.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 11.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 17.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.011 | no |
| 1.44, 0.39, 0.45 | -y (-90) | -73.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | -73.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.052 FAILS margin | -73.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.011 FAILS margin | no |
| 1.44, 0.39, 0.45 | +x (0) | 3.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 11.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 16.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.011 | no |
| 1.44, 0.39, 0.45 | -x (180) | 3.4 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 11.2 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.052 | 17.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.011 | no |
| 1.44, 0.41, 0.45 | +y (90) | 1.1 deg (arm4) (wrist 0.93 mm), 0.300/0.230, 0.065, 0.454, 0.087 FAILS reach+margin | 7.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | 14.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.054 | no |
| 1.44, 0.41, 0.45 | -y (-90) | -76.5 deg (arm1) (wrist 0.93 mm), 0.300/0.230, 0.065, 0.454, 0.087 FAILS reach+margin | -76.5 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | -76.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.054 FAILS margin | no |
| 1.44, 0.41, 0.45 | +x (0) | 1.1 deg (arm4) (wrist 0.93 mm), 0.300/0.230, 0.065, 0.454, 0.087 FAILS reach+margin | 7.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | 13.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.054 | no |
| 1.44, 0.41, 0.45 | -x (180) | 1.1 deg (arm4) (wrist 0.93 mm), 0.300/0.230, 0.065, 0.454, 0.087 FAILS reach+margin | 7.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | 14.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.054 | no |
| 1.46, 0.35, 0.45 | +y (90) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | 13.8 deg (arm3) (wrist 0.78 mm), 0.289/0.211, 0.052, 0.449, -0.008 FAILS reach+elbow | 13.8 deg (arm3) (wrist 15.14 mm), 0.283/0.209, 0.057, 0.445, -0.009 FAILS reach+elbow | no |
| 1.46, 0.35, 0.45 | -y (-90) | -69.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.045 FAILS margin | -69.8 deg (arm1) (wrist 0.78 mm), 0.289/0.211, 0.052, 0.449, -0.008 FAILS reach+margin+elbow | -69.8 deg (arm1) (wrist 15.14 mm), 0.283/0.209, 0.057, 0.445, -0.009 FAILS reach+margin+elbow | no |
| 1.46, 0.35, 0.45 | +x (0) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | 13.8 deg (arm3) (wrist 0.78 mm), 0.289/0.211, 0.052, 0.449, -0.008 FAILS reach+elbow | 13.8 deg (arm3) (wrist 15.14 mm), 0.283/0.209, 0.057, 0.445, -0.009 FAILS reach+elbow | no |
| 1.46, 0.35, 0.45 | -x (180) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.045 | 13.8 deg (arm3) (wrist 0.78 mm), 0.289/0.211, 0.052, 0.449, -0.008 FAILS reach+elbow | 13.8 deg (arm3) (wrist 15.14 mm), 0.283/0.209, 0.057, 0.445, -0.009 FAILS reach+elbow | no |
| 1.46, 0.37, 0.45 | +y (90) | 8.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 15.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.050 | 13.8 deg (arm3) (wrist 1.64 mm), 0.283/0.200, 0.047, 0.445, -0.002 FAILS reach+elbow | no |
| 1.46, 0.37, 0.45 | -y (-90) | -72.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | -72.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.050 FAILS margin | -72.2 deg (arm1) (wrist 1.64 mm), 0.283/0.200, 0.047, 0.445, -0.002 FAILS reach+margin+elbow | no |
| 1.46, 0.37, 0.45 | +x (0) | 8.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 15.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.050 | 13.8 deg (arm3) (wrist 1.64 mm), 0.283/0.200, 0.047, 0.445, -0.002 FAILS reach+elbow | no |
| 1.46, 0.37, 0.45 | -x (180) | 8.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.070 FAILS margin | 15.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.050 | 13.8 deg (arm3) (wrist 1.64 mm), 0.283/0.200, 0.047, 0.445, -0.002 FAILS reach+elbow | no |
| 1.46, 0.39, 0.45 | +y (90) | 5.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 12.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 18.7 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.46, 0.39, 0.45 | -y (-90) | -74.6 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | -74.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.074 FAILS margin | -74.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 FAILS margin | no |
| 1.46, 0.39, 0.45 | +x (0) | 5.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 12.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 15.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.46, 0.39, 0.45 | -x (180) | 5.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.088 FAILS margin | 12.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.074 | 18.7 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.052 | no |
| 1.46, 0.41, 0.45 | +y (90) | 2.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.102 FAILS margin | 9.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.092 FAILS margin | 15.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.075 | no |
| 1.46, 0.41, 0.45 | -y (-90) | -77.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.102 FAILS margin | -77.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.092 FAILS margin | -77.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.075 FAILS margin | no |
| 1.46, 0.41, 0.45 | +x (0) | 2.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.102 FAILS margin | 9.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.092 FAILS margin | 12.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.075 | no |
| 1.46, 0.41, 0.45 | -x (180) | 2.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.102 FAILS margin | 9.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.092 FAILS margin | 15.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.075 | no |
| 1.48, 0.35, 0.45 | +y (90) | 12.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.067 | 20.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.044 | 13.8 deg (arm3) (wrist 5.43 mm), 0.283/0.202, 0.049, 0.445, -0.005 FAILS reach+elbow | no |
| 1.48, 0.35, 0.45 | -y (-90) | -70.6 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.067 FAILS margin | -70.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.044 FAILS margin | -70.6 deg (arm1) (wrist 5.43 mm), 0.283/0.202, 0.049, 0.445, -0.005 FAILS reach+margin+elbow | no |
| 1.48, 0.35, 0.45 | +x (0) | 12.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.067 | 19.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.044 | 13.8 deg (arm3) (wrist 5.43 mm), 0.283/0.202, 0.049, 0.445, -0.005 FAILS reach+elbow | no |
| 1.48, 0.35, 0.45 | -x (180) | 12.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.067 | 20.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.044 | 13.8 deg (arm3) (wrist 5.43 mm), 0.283/0.202, 0.049, 0.445, -0.005 FAILS reach+elbow | no |
| 1.48, 0.37, 0.45 | +y (90) | 10.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.087 | 17.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.072 | 23.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.045 | yes |
| 1.48, 0.37, 0.45 | -y (-90) | -72.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.087 FAILS margin | -72.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.072 FAILS margin | -72.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.045 FAILS margin | no |
| 1.48, 0.37, 0.45 | +x (0) | 10.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.087 | 17.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.072 | 17.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.045 | yes |
| 1.48, 0.37, 0.45 | -x (180) | 10.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.087 | 17.8 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.072 | 21.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.045 | yes |
| 1.48, 0.39, 0.45 | +y (90) | 7.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.103 FAILS margin | 14.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.091 | 20.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.073 | no |
| 1.48, 0.39, 0.45 | -y (-90) | -75.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.103 FAILS margin | -75.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.091 FAILS margin | -75.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.073 FAILS margin | no |
| 1.48, 0.39, 0.45 | +x (0) | 7.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.103 FAILS margin | 14.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.091 | 14.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.073 | no |
| 1.48, 0.39, 0.45 | -x (180) | 7.5 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.103 FAILS margin | 14.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.091 | 20.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.073 | no |
| 1.48, 0.41, 0.45 | +y (90) | 4.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 11.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.106 | 17.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.092 | no |
| 1.48, 0.41, 0.45 | -y (-90) | -77.7 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | -77.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.106 FAILS margin | -77.7 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.092 FAILS margin | no |
| 1.48, 0.41, 0.45 | +x (0) | 4.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 11.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.106 | 12.3 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.092 | no |
| 1.48, 0.41, 0.45 | -x (180) | 4.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 11.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.106 | 17.2 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.092 | no |
| 1.50, 0.33, 0.45 | +y (90) | 14.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.062 | 24.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.033 | 13.8 deg (arm3) (wrist 10.51 mm), 0.283/0.208, 0.052, 0.445, -0.007 FAILS reach+elbow | no |
| 1.50, 0.33, 0.45 | -y (-90) | -69.3 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.062 FAILS margin | -69.3 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.033 FAILS margin | -69.3 deg (arm1) (wrist 10.51 mm), 0.283/0.208, 0.052, 0.445, -0.007 FAILS reach+margin+elbow | no |
| 1.50, 0.33, 0.45 | +x (0) | 14.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.062 | 20.7 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.033 | 13.8 deg (arm3) (wrist 10.51 mm), 0.283/0.208, 0.052, 0.445, -0.007 FAILS reach+elbow | no |
| 1.50, 0.33, 0.45 | -x (180) | 14.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.062 | 24.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.033 | 13.8 deg (arm3) (wrist 10.51 mm), 0.283/0.208, 0.052, 0.445, -0.007 FAILS reach+elbow | no |
| 1.50, 0.37, 0.45 | +y (90) | 12.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.101 | 20.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.088 | 25.8 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.067 | yes |
| 1.50, 0.37, 0.45 | -y (-90) | -73.6 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.101 FAILS margin | -73.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.088 FAILS margin | -73.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.067 FAILS margin | no |
| 1.50, 0.37, 0.45 | +x (0) | 12.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.101 | 16.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.088 | 16.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.067 | yes |
| 1.50, 0.37, 0.45 | -x (180) | 12.1 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.101 | 20.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.088 | 23.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.067 | yes |
| 1.50, 0.39, 0.45 | +y (90) | 10.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 17.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.101 | 22.8 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.086 | no |
| 1.50, 0.39, 0.45 | -y (-90) | -75.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | -75.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.101 FAILS margin | -75.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.086 FAILS margin | no |
| 1.50, 0.39, 0.45 | +x (0) | 10.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 14.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.101 | 14.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.086 | no |
| 1.50, 0.39, 0.45 | -x (180) | 10.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.115 FAILS margin | 17.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.101 | 22.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.086 | no |
| 1.50, 0.41, 0.45 | +y (90) | 6.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 13.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.103 | 19.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.089 | no |
| 1.50, 0.41, 0.45 | -y (-90) | -78.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | -78.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.103 FAILS margin | -78.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.089 FAILS margin | no |
| 1.50, 0.41, 0.45 | +x (0) | 6.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 11.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.103 | 11.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.089 | no |
| 1.50, 0.41, 0.45 | -x (180) | 6.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.116 FAILS margin | 13.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.103 | 19.5 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.089 | no |
| 1.52, 0.31, 0.45 | +y (90) | 15.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.053 | 13.8 deg (arm3) (wrist 1.67 mm), 0.289/0.211, 0.053, 0.449, -0.001 FAILS reach+elbow | the hold out of reach (2.2 mm) | no |
| 1.52, 0.31, 0.45 | -y (-90) | -68.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.053 FAILS margin | -68.0 deg (arm1) (wrist 1.67 mm), 0.289/0.211, 0.053, 0.449, -0.001 FAILS reach+margin+elbow | the hold out of reach (2.2 mm) | no |
| 1.52, 0.31, 0.45 | +x (0) | 15.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.053 | 13.8 deg (arm3) (wrist 1.67 mm), 0.289/0.211, 0.053, 0.449, -0.001 FAILS reach+elbow | the hold out of reach (2.2 mm) | no |
| 1.52, 0.31, 0.45 | -x (180) | 15.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.053 | 13.8 deg (arm3) (wrist 1.67 mm), 0.289/0.211, 0.053, 0.449, -0.001 FAILS reach+elbow | the hold out of reach (2.2 mm) | no |
| 1.52, 0.33, 0.45 | +y (90) | 14.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.079 | 24.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 2.09 mm), 0.283/0.202, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.52, 0.33, 0.45 | -y (-90) | -70.0 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.079 FAILS margin | -70.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.058 FAILS margin | -70.0 deg (arm1) (wrist 2.09 mm), 0.283/0.202, 0.047, 0.445, 0.001 FAILS reach+margin | no |
| 1.52, 0.33, 0.45 | +x (0) | 14.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.079 | 20.0 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 2.09 mm), 0.283/0.202, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.52, 0.33, 0.45 | -x (180) | 14.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.079 | 24.4 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.058 | 13.8 deg (arm3) (wrist 2.09 mm), 0.283/0.202, 0.047, 0.445, 0.001 FAILS reach | no |
| 1.52, 0.35, 0.45 | +y (90) | 13.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.089 | 23.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.069 | 30.1 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.043 | yes |
| 1.52, 0.35, 0.45 | -y (-90) | -72.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.089 FAILS margin | -72.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.069 FAILS margin | -72.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.043 FAILS margin | no |
| 1.52, 0.35, 0.45 | +x (0) | 13.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.089 | 17.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.069 | 17.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.043 | yes |
| 1.52, 0.35, 0.45 | -x (180) | 13.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.089 | 23.3 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.069 | 26.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.043 | yes |
| 1.52, 0.37, 0.45 | +y (90) | 12.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 | 22.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.075 | 28.8 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.053 | yes |
| 1.52, 0.37, 0.45 | -y (-90) | -74.2 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.093 FAILS margin | -74.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.075 FAILS margin | -74.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.053 FAILS margin | no |
| 1.52, 0.37, 0.45 | +x (0) | 12.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 | 15.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.075 | 15.8 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.053 | yes |
| 1.52, 0.37, 0.45 | -x (180) | 12.6 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.093 | 22.0 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.075 | 25.2 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.053 | yes |
| 1.52, 0.39, 0.45 | +y (90) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.096 | 19.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.079 | 25.6 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.059 | yes |
| 1.52, 0.39, 0.45 | -y (-90) | -76.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.096 FAILS margin | -76.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.079 FAILS margin | -76.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.059 FAILS margin | no |
| 1.52, 0.39, 0.45 | +x (0) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.096 | 13.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.079 | 13.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.059 | yes |
| 1.52, 0.39, 0.45 | -x (180) | 11.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.096 | 19.9 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.079 | 23.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.059 | yes |
| 1.52, 0.41, 0.45 | +y (90) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 16.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.082 | 22.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.063 | no |
| 1.52, 0.41, 0.45 | -y (-90) | -78.6 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | -78.6 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.082 FAILS margin | -78.6 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.063 FAILS margin | no |
| 1.52, 0.41, 0.45 | +x (0) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 11.4 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.082 | 11.4 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.063 | no |
| 1.52, 0.41, 0.45 | -x (180) | 9.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.098 FAILS margin | 16.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.082 | 22.4 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.063 | no |
| 1.54, 0.31, 0.45 | +y (90) | 16.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.042 | the hold out of reach (5.1 mm) | the hold out of reach (18.4 mm) | no |
| 1.54, 0.31, 0.45 | -y (-90) | -68.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.042 FAILS margin | the hold out of reach (5.1 mm) | the hold out of reach (18.4 mm) | no |
| 1.54, 0.31, 0.45 | +x (0) | 16.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.042 | the hold out of reach (5.1 mm) | the hold out of reach (18.4 mm) | no |
| 1.54, 0.31, 0.45 | -x (180) | 16.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.042 | the hold out of reach (5.1 mm) | the hold out of reach (18.4 mm) | no |
| 1.54, 0.33, 0.45 | +y (90) | 14.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.055 | 19.7 deg (arm3), 0.289/0.211, 0.052, 0.449, 0.006 | the hold out of reach (12.6 mm) | no |
| 1.54, 0.33, 0.45 | -y (-90) | -70.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.055 FAILS margin | -70.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.006 FAILS margin | the hold out of reach (12.6 mm) | no |
| 1.54, 0.33, 0.45 | +x (0) | 14.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.055 | 19.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.006 | the hold out of reach (12.6 mm) | no |
| 1.54, 0.33, 0.45 | -x (180) | 14.9 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.055 | 19.7 deg (arm3), 0.289/0.211, 0.052, 0.449, 0.006 | the hold out of reach (12.6 mm) | no |
| 1.54, 0.35, 0.45 | +y (90) | 13.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.063 | 23.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.031 | the hold out of reach (7.4 mm) | no |
| 1.54, 0.35, 0.45 | -y (-90) | -72.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.063 FAILS margin | -72.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.031 FAILS margin | the hold out of reach (7.4 mm) | no |
| 1.54, 0.35, 0.45 | +x (0) | 13.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.063 | 17.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.031 | the hold out of reach (7.4 mm) | no |
| 1.54, 0.35, 0.45 | -x (180) | 13.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.063 | 23.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.031 | the hold out of reach (7.4 mm) | no |
| 1.54, 0.37, 0.45 | +y (90) | 13.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 22.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.042 | the hold out of reach (3.0 mm) | no |
| 1.54, 0.37, 0.45 | -y (-90) | -74.8 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.069 FAILS margin | -74.8 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.042 FAILS margin | the hold out of reach (3.0 mm) | no |
| 1.54, 0.37, 0.45 | +x (0) | 13.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 15.2 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.042 | the hold out of reach (3.0 mm) | no |
| 1.54, 0.37, 0.45 | -x (180) | 13.0 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.069 | 22.5 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.042 | the hold out of reach (3.0 mm) | no |
| 1.54, 0.39, 0.45 | +y (90) | 11.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.073 | 21.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.049 | 19.5 deg (arm3), 0.283/0.200, 0.047, 0.445, 0.004 | yes |
| 1.54, 0.39, 0.45 | -y (-90) | -76.9 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.073 FAILS margin | -76.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.049 FAILS margin | -76.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.004 FAILS margin | no |
| 1.54, 0.39, 0.45 | +x (0) | 11.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.073 | 13.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.049 | 13.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.004 | yes |
| 1.54, 0.39, 0.45 | -x (180) | 11.7 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.073 | 21.1 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.049 | 19.5 deg (arm3), 0.283/0.200, 0.047, 0.445, 0.004 | yes |
| 1.54, 0.41, 0.45 | +y (90) | 10.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.076 | 19.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.053 | 26.0 deg (arm4), 0.283/0.200, 0.047, 0.445, 0.020 | yes |
| 1.54, 0.41, 0.45 | -y (-90) | -79.1 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.076 FAILS margin | -79.1 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.053 FAILS margin | -79.1 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.020 FAILS margin | no |
| 1.54, 0.41, 0.45 | +x (0) | 10.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.076 | 10.9 deg (arm1), 0.289/0.211, 0.052, 0.449, 0.053 | 10.9 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.020 | yes |
| 1.54, 0.41, 0.45 | -x (180) | 10.3 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.076 | 19.7 deg (arm4), 0.289/0.211, 0.052, 0.449, 0.053 | 24.5 deg (arm1), 0.283/0.200, 0.047, 0.445, 0.020 | yes |
| 1.56, 0.37, 0.45 | +y (90) | 13.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.032 | the hold out of reach (7.0 mm) | the hold out of reach (19.8 mm) | no |
| 1.56, 0.37, 0.45 | -y (-90) | -75.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.032 FAILS margin | the hold out of reach (7.0 mm) | the hold out of reach (19.8 mm) | no |
| 1.56, 0.37, 0.45 | +x (0) | 13.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.032 | the hold out of reach (7.0 mm) | the hold out of reach (19.8 mm) | no |
| 1.56, 0.37, 0.45 | -x (180) | 13.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.032 | the hold out of reach (7.0 mm) | the hold out of reach (19.8 mm) | no |
| 1.56, 0.39, 0.45 | +y (90) | 12.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.040 | the hold out of reach (3.5 mm) | the hold out of reach (16.1 mm) | no |
| 1.56, 0.39, 0.45 | -y (-90) | -77.4 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.040 FAILS margin | the hold out of reach (3.5 mm) | the hold out of reach (16.1 mm) | no |
| 1.56, 0.39, 0.45 | +x (0) | 12.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.040 | the hold out of reach (3.5 mm) | the hold out of reach (16.1 mm) | no |
| 1.56, 0.39, 0.45 | -x (180) | 12.2 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.040 | the hold out of reach (3.5 mm) | the hold out of reach (16.1 mm) | no |
| 1.56, 0.41, 0.45 | +y (90) | 10.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.044 | the hold out of reach (0.9 mm) | the hold out of reach (13.3 mm) | no |
| 1.56, 0.41, 0.45 | -y (-90) | -79.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.044 FAILS margin | the hold out of reach (0.9 mm) | the hold out of reach (13.3 mm) | no |
| 1.56, 0.41, 0.45 | +x (0) | 10.5 deg (arm1), 0.300/0.230, 0.065, 0.454, 0.044 | the hold out of reach (0.9 mm) | the hold out of reach (13.3 mm) | no |
| 1.56, 0.41, 0.45 | -x (180) | 10.8 deg (arm4), 0.300/0.230, 0.065, 0.454, 0.044 | the hold out of reach (0.9 mm) | the hold out of reach (13.3 mm) | no |

## The pairings (the dryer's arm 0.5334 m from a feasible thrower base along the base line)

| thrower (m), facing | order | left base (m) | reach margin (m) | grasps solved / reaching / feasible | wrist miss (mm) | what fails at the reaching grasps | feasible |
| --- | --- | --- | --- | --- | --- | --- | --- |
| (1.50, 0.40, 0.40) +y | -1 | (0.9666, 0.4000, 0.40) | -0.082 | not solved (beyond reach) | - | - | no |
| (1.50, 0.40, 0.40) +y | +1 | (2.0334, 0.4000, 0.40) | -0.952 | not solved (beyond reach) | - | - | no |
| (1.50, 0.40, 0.40) +x | -1 | (1.5000, -0.1334, 0.40) | -0.804 | not solved (beyond reach) | - | - | no |
| (1.50, 0.40, 0.40) +x | +1 | (1.5000, 0.9334, 0.40) | -0.340 | not solved (beyond reach) | - | - | no |
| (1.50, 0.40, 0.40) -x | -1 | (1.5000, -0.1334, 0.40) | -0.804 | not solved (beyond reach) | - | - | no |
| (1.50, 0.40, 0.40) -x | +1 | (1.5000, 0.9334, 0.40) | -0.340 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) +y | -1 | (0.9666, 0.3500, 0.40) | -0.118 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) +y | +1 | (2.0334, 0.3500, 0.40) | -0.970 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) +x | -1 | (1.5000, -0.1834, 0.40) | -0.840 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) +x | +1 | (1.5000, 0.8834, 0.40) | -0.342 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) -x | -1 | (1.5000, -0.1834, 0.40) | -0.840 | not solved (beyond reach) | - | - | no |
| (1.50, 0.35, 0.45) -x | +1 | (1.5000, 0.8834, 0.40) | -0.342 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) +y | -1 | (0.9466, 0.4200, 0.40) | -0.056 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) +y | +1 | (2.0134, 0.4200, 0.40) | -0.927 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) +x | -1 | (1.4800, -0.1134, 0.40) | -0.776 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) +x | +1 | (1.4800, 0.9534, 0.40) | -0.320 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) -x | -1 | (1.4800, -0.1134, 0.40) | -0.776 | not solved (beyond reach) | - | - | no |
| (1.48, 0.42, 0.40) -x | +1 | (1.4800, 0.9534, 0.40) | -0.320 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) +y | -1 | (0.9666, 0.4200, 0.40) | -0.068 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) +y | +1 | (2.0334, 0.4200, 0.40) | -0.946 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) +x | -1 | (1.5000, -0.1134, 0.40) | -0.790 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) +x | +1 | (1.5000, 0.9534, 0.40) | -0.339 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) -x | -1 | (1.5000, -0.1134, 0.40) | -0.790 | not solved (beyond reach) | - | - | no |
| (1.50, 0.42, 0.40) -x | +1 | (1.5000, 0.9534, 0.40) | -0.339 | not solved (beyond reach) | - | - | no |
| (1.50, 0.44, 0.40) +y | -1 | (0.9666, 0.4400, 0.40) | -0.055 | not solved (beyond reach) | - | - | no |
| (1.50, 0.44, 0.40) +y | +1 | (2.0334, 0.4400, 0.40) | -0.939 | not solved (beyond reach) | - | - | no |
| (1.50, 0.44, 0.40) -x | -1 | (1.5000, -0.0934, 0.40) | -0.776 | not solved (beyond reach) | - | - | no |
| (1.50, 0.44, 0.40) -x | +1 | (1.5000, 0.9734, 0.40) | -0.340 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) +y | -1 | (0.9466, 0.3700, 0.40) | -0.092 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) +y | +1 | (2.0134, 0.3700, 0.40) | -0.944 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) +x | -1 | (1.4800, -0.1634, 0.40) | -0.813 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) +x | +1 | (1.4800, 0.9034, 0.40) | -0.322 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) -x | -1 | (1.4800, -0.1634, 0.40) | -0.813 | not solved (beyond reach) | - | - | no |
| (1.48, 0.37, 0.45) -x | +1 | (1.4800, 0.9034, 0.40) | -0.322 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) +y | -1 | (0.9666, 0.3700, 0.40) | -0.103 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) +y | +1 | (2.0334, 0.3700, 0.40) | -0.963 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) +x | -1 | (1.5000, -0.1634, 0.40) | -0.826 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) +x | +1 | (1.5000, 0.9034, 0.40) | -0.341 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) -x | -1 | (1.5000, -0.1634, 0.40) | -0.826 | not solved (beyond reach) | - | - | no |
| (1.50, 0.37, 0.45) -x | +1 | (1.5000, 0.9034, 0.40) | -0.341 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) +y | -1 | (0.9866, 0.3500, 0.40) | -0.129 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) +y | +1 | (2.0534, 0.3500, 0.40) | -0.988 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) +x | -1 | (1.5200, -0.1834, 0.40) | -0.853 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) +x | +1 | (1.5200, 0.8834, 0.40) | -0.361 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) -x | -1 | (1.5200, -0.1834, 0.40) | -0.853 | not solved (beyond reach) | - | - | no |
| (1.52, 0.35, 0.45) -x | +1 | (1.5200, 0.8834, 0.40) | -0.361 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) +y | -1 | (0.9866, 0.3700, 0.40) | -0.115 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) +y | +1 | (2.0534, 0.3700, 0.40) | -0.981 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) +x | -1 | (1.5200, -0.1634, 0.40) | -0.839 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) +x | +1 | (1.5200, 0.9034, 0.40) | -0.360 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) -x | -1 | (1.5200, -0.1634, 0.40) | -0.839 | not solved (beyond reach) | - | - | no |
| (1.52, 0.37, 0.45) -x | +1 | (1.5200, 0.9034, 0.40) | -0.360 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) +y | -1 | (0.9866, 0.3900, 0.40) | -0.101 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) +y | +1 | (2.0534, 0.3900, 0.40) | -0.974 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) +x | -1 | (1.5200, -0.1434, 0.40) | -0.825 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) +x | +1 | (1.5200, 0.9234, 0.40) | -0.359 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) -x | -1 | (1.5200, -0.1434, 0.40) | -0.825 | not solved (beyond reach) | - | - | no |
| (1.52, 0.39, 0.45) -x | +1 | (1.5200, 0.9234, 0.40) | -0.359 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) +y | -1 | (1.0066, 0.3900, 0.40) | -0.113 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) +y | +1 | (2.0734, 0.3900, 0.40) | -0.992 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) +x | -1 | (1.5400, -0.1434, 0.40) | -0.838 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) +x | +1 | (1.5400, 0.9234, 0.40) | -0.378 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) -x | -1 | (1.5400, -0.1434, 0.40) | -0.838 | not solved (beyond reach) | - | - | no |
| (1.54, 0.39, 0.45) -x | +1 | (1.5400, 0.9234, 0.40) | -0.378 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) +y | -1 | (1.0066, 0.4100, 0.40) | -0.100 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) +y | +1 | (2.0734, 0.4100, 0.40) | -0.986 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) +x | -1 | (1.5400, -0.1234, 0.40) | -0.824 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) +x | +1 | (1.5400, 0.9434, 0.40) | -0.378 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) -x | -1 | (1.5400, -0.1234, 0.40) | -0.824 | not solved (beyond reach) | - | - | no |
| (1.54, 0.41, 0.45) -x | +1 | (1.5400, 0.9434, 0.40) | -0.378 | not solved (beyond reach) | - | - | no |

## The nearest miss

The thrower at (1.50, 0.44, 0.40) facing +y, the dryer's arm at (0.9666, 0.4400, 0.40) (order -1): every wrist frame beyond the shoulder's reach by 0.055 m.

## The smallest change that would make it

From the best thrower candidate (1.50, 0.40, 0.40) facing +y:

| change | order | left base (m) | reach margin (m) | result |
| --- | --- | --- | --- | --- |
| spacing 0.550 m | -1 | (0.9500, 0.4000, 0.40) | -0.072 | beyond reach |
| spacing 0.600 m | -1 | (0.9000, 0.4000, 0.40) | -0.044 | beyond reach |
| spacing 0.650 m | -1 | (0.8500, 0.4000, 0.40) | -0.018 | beyond reach |
| spacing 0.700 m | -1 | (0.8000, 0.4000, 0.40) | +0.006 | wrist miss 22.6 mm, fails - |
| spacing 0.750 m | -1 | (0.7500, 0.4000, 0.40) | +0.026 | wrist miss 4.4 mm, fails - |
| spacing 0.800 m | -1 | (0.7000, 0.4000, 0.40) | +0.044 | wrist miss 0.1 mm, fails - |
| spacing 0.850 m | -1 | (0.6500, 0.4000, 0.40) | +0.059 | wrist miss 9.4 mm, fails - |
| spacing 0.900 m | -1 | (0.6000, 0.4000, 0.40) | +0.069 | wrist miss 17.7 mm, fails - |
| spacing 0.950 m | -1 | (0.5500, 0.4000, 0.40) | +0.077 | wrist miss 8.0 mm, fails - |
| spacing 1.000 m | -1 | (0.5000, 0.4000, 0.40) | +0.081 | wrist miss 7.1 mm, fails - |
| spacing 1.050 m | -1 | (0.4500, 0.4000, 0.40) | +0.081 | wrist miss 12.4 mm, fails - |
| spacing 1.100 m | -1 | (0.4000, 0.4000, 0.40) | +0.077 | wrist miss 9.2 mm, fails - |
| spacing 0.550 m | +1 | (2.0500, 0.4000, 0.40) | -0.968 | beyond reach |
| spacing 0.600 m | +1 | (2.1000, 0.4000, 0.40) | -1.014 | beyond reach |
| spacing 0.650 m | +1 | (2.1500, 0.4000, 0.40) | -1.060 | beyond reach |
| spacing 0.700 m | +1 | (2.2000, 0.4000, 0.40) | -1.107 | beyond reach |
| spacing 0.750 m | +1 | (2.2500, 0.4000, 0.40) | -1.153 | beyond reach |
| spacing 0.800 m | +1 | (2.3000, 0.4000, 0.40) | -1.200 | beyond reach |
| spacing 0.850 m | +1 | (2.3500, 0.4000, 0.40) | -1.247 | beyond reach |
| spacing 0.900 m | +1 | (2.4000, 0.4000, 0.40) | -1.294 | beyond reach |
| spacing 0.950 m | +1 | (2.4500, 0.4000, 0.40) | -1.341 | beyond reach |
| spacing 1.000 m | +1 | (2.5000, 0.4000, 0.40) | -1.389 | beyond reach |
| spacing 1.050 m | +1 | (2.5500, 0.4000, 0.40) | -1.436 | beyond reach |
| spacing 1.100 m | +1 | (2.6000, 0.4000, 0.40) | -1.484 | beyond reach |
| left block 0.05 m at the rig's spacing | -1 | (0.9666, 0.4000, 0.45) | -0.063 | beyond reach |
| left block 0.10 m at the rig's spacing | -1 | (0.9666, 0.4000, 0.50) | -0.048 | beyond reach |
| left block 0.15 m at the rig's spacing | -1 | (0.9666, 0.4000, 0.55) | -0.036 | beyond reach |
| left block 0.05 m at the rig's spacing | +1 | (2.0334, 0.4000, 0.45) | -0.943 | beyond reach |
| left block 0.10 m at the rig's spacing | +1 | (2.0334, 0.4000, 0.50) | -0.934 | beyond reach |
| left block 0.15 m at the rig's spacing | +1 | (2.0334, 0.4000, 0.55) | -0.928 | beyond reach |

### Where the dryer's arm can stand (the free scan)

the dryer's arm's base over x 0.3-1.3, y 0.3-0.95 m (steps of 0.05) with the facing +y on the table, holding the x1.6 dryer's handle with S5's clearances against this thrower's three throws; from_the_rig_slot_m: the distance from the rig's left slot (SPACING along the base line, either order); gap_m and line_angle_from_x_edge_deg: the pair that base would make.

| left base (m) | from the rig's slot (m) | gap to the thrower (m) | line angle from the x edge (deg) | the grasp (ysign, roll, slide), joint margin, right arm, dryer, table |
| --- | --- | --- | --- | --- |
| (0.85, 0.65, 0.40) | 0.276 | 0.696 | 21.0 | (-1, 20, 0.045), 4.2 deg, 0.189, -0.0002, 0.082 |
| (0.75, 0.60, 0.40) | 0.295 | 0.776 | 14.9 | (-1, 30, 0.045), 6.5 deg, 0.243, 0.0005, 0.082 |
| (0.85, 0.70, 0.40) | 0.322 | 0.716 | 24.8 | (-1, 20, 0.055), 7.2 deg, 0.216, 0.0019, 0.082 |
| (0.75, 0.65, 0.40) | 0.331 | 0.791 | 18.4 | (-1, 30, 0.035), 11.6 deg, 0.252, -0.0017, 0.082 |
| (0.70, 0.60, 0.40) | 0.333 | 0.825 | 14.0 | (-1, 40, 0.065), 10.0 deg, 0.289, 0.0050, 0.082 |
| (0.80, 0.70, 0.40) | 0.343 | 0.762 | 23.2 | (-1, 20, 0.045), 9.6 deg, 0.207, -0.0002, 0.082 |
| (0.65, 0.55, 0.40) | 0.350 | 0.863 | 10.0 | (-1, 40, 0.045), 3.6 deg, 0.317, 0.0015, 0.082 |
| (0.95, 0.75, 0.40) | 0.350 | 0.652 | 32.5 | (-1, 10, 0.065), 5.1 deg, 0.189, 0.0032, 0.082 |
| (0.90, 0.75, 0.40) | 0.356 | 0.695 | 30.3 | (-1, 10, 0.045), 2.0 deg, 0.178, -0.0006, 0.082 |
| (0.70, 0.65, 0.40) | 0.365 | 0.838 | 17.4 | (-1, 30, 0.045), 7.7 deg, 0.242, 0.0005, 0.082 |
| (0.75, 0.70, 0.40) | 0.370 | 0.808 | 21.8 | (-1, 20, 0.045), 1.7 deg, 0.201, -0.0002, 0.082 |
| (0.65, 0.60, 0.40) | 0.374 | 0.873 | 13.2 | (-1, 40, 0.045), 11.8 deg, 0.303, 0.0015, 0.082 |
| (0.60, 0.55, 0.40) | 0.396 | 0.912 | 9.5 | (-1, 50, 0.045), 15.7 deg, 0.369, 0.0021, 0.082 |
| (0.70, 0.70, 0.40) | 0.401 | 0.854 | 20.6 | (-1, 30, 0.025), 10.5 deg, 0.271, -0.0036, 0.082 |
| (0.65, 0.65, 0.40) | 0.403 | 0.886 | 16.4 | (-1, 40, 0.035), 13.5 deg, 0.308, -0.0004, 0.082 |
| (0.75, 0.75, 0.40) | 0.412 | 0.828 | 25.0 | (-1, 20, 0.045), 6.7 deg, 0.244, -0.0002, 0.082 |
| (0.85, 0.80, 0.40) | 0.417 | 0.763 | 31.6 | (-1, 10, 0.045), 1.1 deg, 0.243, -0.0003, 0.082 |
| (0.60, 0.60, 0.40) | 0.418 | 0.922 | 12.5 | (-1, 50, 0.045), 10.9 deg, 0.365, 0.0024, 0.081 |
| (0.55, 0.50, 0.40) | 0.428 | 0.955 | 6.0 | (-1, 50, 0.045), 1.1 deg, 0.406, 0.0023, 0.082 |
| (0.80, 0.80, 0.40) | 0.433 | 0.806 | 29.7 | (-1, 10, 0.045), 3.7 deg, 0.214, -0.0006, 0.082 |
| (0.65, 0.70, 0.40) | 0.436 | 0.901 | 19.4 | (-1, 30, 0.045), 9.6 deg, 0.244, 0.0005, 0.082 |
| (0.70, 0.75, 0.40) | 0.440 | 0.873 | 23.6 | (-1, 20, 0.045), 9.8 deg, 0.218, -0.0002, 0.082 |
| (0.55, 0.55, 0.40) | 0.443 | 0.962 | 9.0 | (-1, 50, 0.045), 3.5 deg, 0.386, 0.0024, 0.082 |
| (0.60, 0.65, 0.40) | 0.444 | 0.934 | 15.5 | (-1, 40, 0.045), 8.2 deg, 0.303, 0.0015, 0.082 |
| (0.75, 0.80, 0.40) | 0.455 | 0.850 | 28.1 | (-1, 10, 0.035), 5.6 deg, 0.190, -0.0029, 0.082 |
| (0.55, 0.60, 0.40) | 0.462 | 0.971 | 11.9 | (-1, 50, 0.045), 8.9 deg, 0.372, 0.0024, 0.082 |
| (0.65, 0.75, 0.40) | 0.472 | 0.919 | 22.4 | (-1, 30, 0.045), 1.1 deg, 0.292, 0.0004, 0.082 |
| (0.60, 0.70, 0.40) | 0.474 | 0.949 | 18.4 | (-1, 40, 0.045), 13.6 deg, 0.303, 0.0015, 0.082 |
| (0.70, 0.80, 0.40) | 0.481 | 0.894 | 26.6 | (-1, 10, 0.055), 1.1 deg, 0.183, 0.0014, 0.082 |
| (0.55, 0.65, 0.40) | 0.486 | 0.982 | 14.7 | (-1, 50, 0.045), 17.5 deg, 0.360, 0.0024, 0.082 |
| (0.50, 0.55, 0.40) | 0.490 | 1.011 | 8.5 | (-1, 60, 0.045), 12.1 deg, 0.439, 0.0034, 0.082 |
| (1.00, 0.90, 0.40) | 0.501 | 0.707 | 45.0 | (+1, 30, 0.065), 9.1 deg, 0.280, -0.0027, 0.082 |
| (0.60, 0.75, 0.40) | 0.507 | 0.966 | 21.3 | (-1, 30, 0.045), 13.4 deg, 0.256, 0.0005, 0.082 |
| (1.05, 0.90, 0.40) | 0.507 | 0.673 | 48.0 | (+1, 30, 0.065), 10.2 deg, 0.280, -0.0029, 0.082 |
| (0.50, 0.60, 0.40) | 0.508 | 1.020 | 11.3 | (-1, -60, 0.025), 18.8 deg, 0.375, -0.0030, 0.082 |
| (0.55, 0.70, 0.40) | 0.513 | 0.996 | 17.5 | (-1, -60, 0.025), 12.9 deg, 0.363, -0.0034, 0.082 |
| (0.45, 0.50, 0.40) | 0.526 | 1.055 | 5.4 | (-1, -50, 0.025), 2.6 deg, 0.392, -0.0039, 0.082 |
| (0.50, 0.65, 0.40) | 0.529 | 1.031 | 14.0 | (-1, -60, 0.025), 14.7 deg, 0.386, -0.0034, 0.082 |
| (0.45, 0.55, 0.40) | 0.538 | 1.061 | 8.1 | (-1, -50, 0.035), 5.6 deg, 0.401, -0.0016, 0.082 |
| (0.60, 0.80, 0.40) | 0.543 | 0.985 | 24.0 | (-1, 20, 0.045), 10.1 deg, 0.240, -0.0002, 0.082 |
| (0.55, 0.75, 0.40) | 0.544 | 1.012 | 20.2 | (-1, -60, 0.035), 18.8 deg, 0.378, -0.0011, 0.082 |
| (0.45, 0.60, 0.40) | 0.554 | 1.069 | 10.8 | (-1, -50, 0.025), 11.6 deg, 0.403, -0.0039, 0.082 |
| (0.50, 0.70, 0.40) | 0.555 | 1.044 | 16.7 | (-1, -50, 0.025), 11.6 deg, 0.403, -0.0039, 0.082 |
| (1.05, 0.95, 0.40) | 0.556 | 0.711 | 50.7 | (+1, 30, 0.065), 14.0 deg, 0.302, -0.0027, 0.082 |
| (0.45, 0.65, 0.40) | 0.574 | 1.079 | 13.4 | (-1, -50, 0.045), 17.6 deg, 0.412, 0.0007, 0.081 |
| (0.40, 0.50, 0.40) | 0.575 | 1.105 | 5.2 | (-1, -50, 0.025), 11.7 deg, 0.403, -0.0039, 0.082 |
| (0.55, 0.80, 0.40) | 0.578 | 1.031 | 22.8 | (-1, 30, 0.025), 12.1 deg, 0.278, -0.0036, 0.082 |
| (0.60, 0.85, 0.40) | 0.580 | 1.006 | 26.6 | (-1, -60, 0.025), 7.7 deg, 0.351, -0.0034, 0.082 |
| (0.50, 0.75, 0.40) | 0.583 | 1.059 | 19.3 | (-1, -50, 0.045), 16.6 deg, 0.414, 0.0007, 0.082 |
| (0.40, 0.55, 0.40) | 0.586 | 1.110 | 7.8 | (-1, -50, 0.025), 17.6 deg, 0.407, -0.0039, 0.082 |
| (0.45, 0.70, 0.40) | 0.597 | 1.092 | 15.9 | (-1, 60, 0.045), 8.8 deg, 0.442, 0.0034, 0.082 |
| (0.40, 0.60, 0.40) | 0.601 | 1.118 | 10.3 | (-1, -50, 0.045), 15.9 deg, 0.415, 0.0007, 0.082 |
| (0.55, 0.85, 0.40) | 0.613 | 1.051 | 25.3 | (-1, -40, 0.025), 15.7 deg, 0.413, -0.0037, 0.082 |
| (0.50, 0.80, 0.40) | 0.615 | 1.077 | 21.8 | (-1, -40, 0.045), 15.3 deg, 0.418, 0.0006, 0.082 |
| (0.40, 0.65, 0.40) | 0.619 | 1.128 | 12.8 | (-1, -40, 0.025), 11.2 deg, 0.412, -0.0037, 0.082 |
| (0.60, 0.90, 0.40) | 0.620 | 1.030 | 29.1 | (-1, -60, 0.045), 18.4 deg, 0.380, 0.0010, 0.082 |
| (0.45, 0.75, 0.40) | 0.624 | 1.107 | 18.4 | (-1, 60, 0.045), 17.7 deg, 0.428, 0.0034, 0.082 |
| (0.35, 0.50, 0.40) | 0.625 | 1.154 | 5.0 | (-1, -40, 0.045), 1.1 deg, 0.412, 0.0002, 0.082 |
| (0.35, 0.55, 0.40) | 0.635 | 1.160 | 7.4 | (-1, -50, 0.045), 14.9 deg, 0.417, 0.0007, 0.082 |
| (0.40, 0.70, 0.40) | 0.641 | 1.140 | 15.3 | (-1, -40, 0.045), 13.9 deg, 0.418, 0.0006, 0.082 |
| (0.35, 0.60, 0.40) | 0.648 | 1.167 | 9.9 | (-1, -40, 0.025), 14.1 deg, 0.413, -0.0037, 0.082 |
| (0.50, 0.85, 0.40) | 0.648 | 1.097 | 24.2 | (-1, -20, 0.045), 9.6 deg, 0.431, -0.0005, 0.082 |
| (0.45, 0.80, 0.40) | 0.653 | 1.124 | 20.9 | (-1, -30, 0.045), 11.2 deg, 0.422, 0.0005, 0.082 |
| (0.35, 0.65, 0.40) | 0.665 | 1.177 | 12.3 | (-1, -40, 0.045), 13.6 deg, 0.418, 0.0006, 0.082 |
| (0.40, 0.75, 0.40) | 0.666 | 1.154 | 17.7 | (-1, -30, 0.045), 13.0 deg, 0.423, 0.0005, 0.082 |
| (0.30, 0.50, 0.40) | 0.674 | 1.204 | 4.8 | (-1, -40, 0.055), 7.0 deg, 0.418, 0.0028, 0.082 |
| (0.30, 0.55, 0.40) | 0.683 | 1.209 | 7.1 | (-1, -40, 0.035), 15.6 deg, 0.415, -0.0016, 0.082 |
| (0.45, 0.85, 0.40) | 0.685 | 1.142 | 23.2 | (-1, -10, 0.045), 4.4 deg, 0.440, -0.0011, 0.082 |
| (0.35, 0.70, 0.40) | 0.686 | 1.188 | 14.6 | (-1, -30, 0.025), 12.9 deg, 0.418, -0.0032, 0.082 |
| (0.55, 0.95, 0.40) | 0.690 | 1.098 | 30.1 | (+1, 30, 0.025), 13.5 deg, 0.502, -0.0090, 0.082 |
| (0.40, 0.80, 0.40) | 0.694 | 1.170 | 20.0 | (-1, -20, 0.045), 9.4 deg, 0.431, -0.0005, 0.082 |
| (0.30, 0.60, 0.40) | 0.696 | 1.217 | 9.5 | (-1, -40, 0.045), 13.4 deg, 0.418, 0.0006, 0.082 |
| (0.35, 0.75, 0.40) | 0.709 | 1.202 | 16.9 | (-1, -30, 0.025), 3.6 deg, 0.414, -0.0032, 0.082 |
| (0.30, 0.65, 0.40) | 0.712 | 1.226 | 11.8 | (-1, -30, 0.035), 9.7 deg, 0.420, -0.0014, 0.082 |
| (0.30, 0.70, 0.40) | 0.731 | 1.237 | 14.0 | (-1, -30, 0.045), 10.4 deg, 0.422, 0.0005, 0.082 |
| (0.35, 0.80, 0.40) | 0.735 | 1.218 | 19.2 | (-1, -20, 0.045), 2.2 deg, 0.428, -0.0005, 0.082 |
| (0.30, 0.75, 0.40) | 0.753 | 1.250 | 16.3 | (-1, -20, 0.045), 9.4 deg, 0.431, -0.0005, 0.082 |
| (0.40, 0.90, 0.40) | 0.756 | 1.208 | 24.4 | (-1, 60, 0.045), 1.1 deg, 0.451, 0.0034, 0.082 |
| (0.30, 0.80, 0.40) | 0.777 | 1.265 | 18.4 | (-1, -10, 0.045), 1.1 deg, 0.441, -0.0011, 0.082 |
| (0.40, 0.95, 0.40) | 0.790 | 1.230 | 26.6 | (-1, 50, 0.025), 1.1 deg, 0.434, -0.0009, 0.082 |


## The jet shifted (R29)

The controller's ruling after the study: the gap stands at 0.5334 m and the jet moves. the dryer's arm upstream of the thrower and toward the jet (the other order, downstream, cannot hold a dryer upstream of the crossing: not tried). both arms face the base line's normal with the positive y component, toward the jet's axis line y = 1 (gen_throw_motion.rig_facing_deg: the yaw 90 - the angle; 180 for the line along y): the corrected rule after the review of 517b692 (the first version took the normal toward the outlet point, which flipped on the 45 deg line between s 0.22 and 0.23; every row here is evaluated under the corrected rule). The jet's cylinder is translated along its axis by s (the outlet at 0.675 + s; the x1.6 dryer's mouth on it); s scanned over 0.1-0.6 m, the base line's angle over 0-90 deg (in 5 deg); the thrower's base first at the study's best. the smallest s at which some pair meets every rule, refined to 0.01 m; at that s the largest smallest joint margin over the four throws' arm margins and the left arm's. 1027 s on the CPU.

**The facing corrected (the review of 517b692).** The first version of this scan faced both arms along the base line's normal toward the outlet POINT (0.675 + s, 1); on a line that the outlet point lies on the thrower's side of, that normal is the -y one and turned the arms away from the jet (on the 45 deg line it flipped between s 0.22 and 0.23, so the 45 deg rows at s 0.20-0.22 were never tried at the yaw 45). The ruled facing is the line's normal with the positive y component, toward the jet's axis line y = 1 (gen_throw_motion.rig_facing_deg: the yaw 90 - the angle, 180 for the line along y); every row of this section is evaluated under it (the scan rerun whole, no row of the first version kept). The rows the correction turned: the line 40 deg at s 0.10 (the yaw 50, the first version's 230); the line 45 deg at s 0.10-0.20 (7 rows) (the yaw 45, the first version's 225); the line 50 deg at s 0.10-0.20 (7 rows) (the yaw 40, the first version's 220); the line 55 deg at s 0.10-0.20 (7 rows) (the yaw 35, the first version's 215); the line 60 deg at s 0.10-0.20 (7 rows) (the yaw 30, the first version's 210); the line 65 deg at s 0.10-0.20 (7 rows) (the yaw 25, the first version's 205); the line 70 deg at s 0.10-0.20 (7 rows) (the yaw 20, the first version's 200); the line 75 deg at s 0.10-0.20 (7 rows) (the yaw 15, the first version's 195); the line 80 deg at s 0.10-0.20 (7 rows) (the yaw 10, the first version's 190); the line 85 deg at s 0.10-0.20 (7 rows) (the yaw 5, the first version's 185). Of them 1 meet every rule now: s 0.20 at 45 deg (the smallest margin 10.3 deg).

**Chosen (R29):** s = 0.20 m (the outlet at x = 0.875 m, the plume 1.09 m from the outlet at the crossing), the line 45 deg from the x edge, both arms facing the yaw 45.0 deg; the thrower at (1.50, 0.40, 0.40), the dryer's arm at (1.1228, 0.7772, 0.40); the smallest joint margin 10.3 deg (the thrower's 17.3; the left arm's 10.3, the grasp (-1, -20, 0.025), 4 fingers on the handle, the right arm's path 0.200 m, the jet 0.191 m, the arm 0.030 m from the dryer).

The four throws at the chosen facing (the keep-outs against the shifted outlet):

| throw | arm margin (deg) | arm to the axis until / after t_r (m) | hand after t_r (m) | dryer x1.6 (m) | elbow (m) |
| --- | --- | --- | --- | --- | --- |
| rig_h093 | 17.3 (arm4) | 0.300 / 0.230 | 0.065 | 0.344 | 0.098 |
| rig_h097 | 25.1 (arm4) | 0.289 / 0.211 | 0.052 | 0.336 | 0.074 |
| rig_h100 | 26.5 (arm3) | 0.283 / 0.200 | 0.047 | 0.331 | 0.035 |
| rig_h106 | 26.5 (arm3) | 0.281 / 0.181 | 0.037 | 0.327 | 0.035 |

### The thrower at (1.50, 0.40, 0.40): the pairs tried (the first solving s 0.20 m, refined to 0.20 m)

| s (m) | angle (deg) | yaw (deg) | left base (m) | the four throws: smallest margin, feasible | left reach margin (m) | grasps solved / reaching / feasible | wrist miss (mm) | what fails | feasible, smallest margin |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.10 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | -0.026 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.003 | 4 / 0 / 0 | 19.8 | - | no |
| 0.10 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.029 | 40 / 0 / 0 | 7.1 | - | no |
| 0.10 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.051 | 50 / 0 / 0 | 8.5 | - | no |
| 0.10 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.066 | 60 / 0 / 0 | 13.2 | - | no |
| 0.10 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.077 | 67 / 0 / 0 | 14.4 | - | no |
| 0.10 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.082 | 70 / 0 / 0 | 7.8 | - | no |
| 0.10 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.080 | 69 / 0 / 0 | 13.5 | - | no |
| 0.10 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.073 | 64 / 0 / 0 | 7.6 | - | no |
| 0.10 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.059 | 56 / 0 / 0 | 8.1 | - | no |
| 0.10 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.040 | 42 / 0 / 0 | 11.8 | - | no |
| 0.10 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.017 | 20 / 0 / 0 | 17.3 | - | no |
| 0.10 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | -0.011 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | -0.043 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.077 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.115 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.154 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.194 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.194 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | -0.002 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.029 | 39 / 0 / 0 | 1.0 | - | no |
| 0.15 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.056 | 55 / 0 / 0 | 14.8 | - | no |
| 0.15 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.079 | 69 / 0 / 0 | 15.6 | - | no |
| 0.15 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.097 | 79 / 0 / 0 | 4.3 | - | no |
| 0.15 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.109 | 87 / 1 / 0 | 0.0 | right_arm x1 | no |
| 0.15 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.116 | 91 / 0 / 0 | 2.2 | - | no |
| 0.15 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.116 | 91 / 0 / 0 | 1.5 | - | no |
| 0.15 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.111 | 88 / 3 / 0 | 0.0 | right_arm x3 | no |
| 0.15 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.099 | 81 / 2 / 0 | 0.0 | jet x2 | no |
| 0.15 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.081 | 70 / 0 / 0 | 10.6 | - | no |
| 0.15 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.059 | 54 / 0 / 0 | 2.9 | - | no |
| 0.15 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.032 | 35 / 0 / 0 | 9.1 | - | no |
| 0.15 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.002 | 1 / 0 / 0 | 306.8 | - | no |
| 0.15 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.032 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.069 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.107 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.147 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.147 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.020 | 27 / 0 / 0 | 9.0 | - | no |
| 0.20 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.052 | 57 / 0 / 0 | 14.6 | - | no |
| 0.20 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.080 | 69 / 0 / 0 | 10.3 | - | no |
| 0.20 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.104 | 85 / 0 / 0 | 9.7 | - | no |
| 0.20 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.125 | 97 / 0 / 0 | 4.1 | - | no |
| 0.20 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.139 | 106 / 0 / 0 | 1.2 | - | no |
| 0.20 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.148 | 111 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.20 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.150 | 113 / 0 / 0 | 2.9 | - | no |
| 0.20 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.146 | 110 / 4 / 0 | 0.3 | right_arm x4 | no |
| 0.20 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.137 | 104 / 8 / 2 | 0.0 | jet x6 | YES, 10.3 |
| 0.20 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.121 | 95 / 0 / 0 | 2.4 | - | no |
| 0.20 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.100 | 80 / 0 / 0 | 3.3 | - | no |
| 0.20 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.075 | 65 / 0 / 0 | 5.7 | - | no |
| 0.20 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.045 | 46 / 0 / 0 | 8.3 | - | no |
| 0.20 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.012 | 14 / 0 / 0 | 31.7 | - | no |
| 0.20 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.024 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.062 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.101 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.101 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.16 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.003 | 3 / 0 / 0 | 25.0 | - | no |
| 0.16 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.034 | 44 / 0 / 0 | 3.0 | - | no |
| 0.16 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.061 | 57 / 0 / 0 | 10.9 | - | no |
| 0.16 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.084 | 72 / 0 / 0 | 10.9 | - | no |
| 0.16 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.103 | 83 / 0 / 0 | 2.1 | - | no |
| 0.16 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.115 | 91 / 3 / 0 | 0.2 | right_arm x3 | no |
| 0.16 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.122 | 96 / 1 / 0 | 0.2 | jet x1 | no |
| 0.16 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.123 | 95 / 0 / 0 | 1.7 | - | no |
| 0.16 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.118 | 92 / 4 / 0 | 0.0 | right_arm x4 | no |
| 0.16 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.107 | 85 / 4 / 0 | 0.0 | jet x4 | no |
| 0.16 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.089 | 74 / 0 / 0 | 4.1 | - | no |
| 0.16 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.068 | 62 / 0 / 0 | 6.0 | - | no |
| 0.16 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.041 | 42 / 0 / 0 | 8.0 | - | no |
| 0.16 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.011 | 11 / 0 / 0 | 29.9 | - | no |
| 0.16 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.023 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.16 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.060 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.16 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.098 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.16 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.138 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.16 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.138 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.17 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.007 | 8 / 0 / 0 | 21.3 | - | no |
| 0.17 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.039 | 48 / 0 / 0 | 2.8 | - | no |
| 0.17 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.066 | 60 / 0 / 0 | 8.0 | - | no |
| 0.17 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.090 | 75 / 0 / 0 | 6.6 | - | no |
| 0.17 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.108 | 87 / 0 / 0 | 2.3 | - | no |
| 0.17 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.121 | 95 / 1 / 0 | 0.4 | right_arm x1 | no |
| 0.17 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.129 | 99 / 2 / 0 | 0.0 | right_arm x2 | no |
| 0.17 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.130 | 100 / 0 / 0 | 1.9 | - | no |
| 0.17 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.125 | 97 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.17 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.114 | 90 / 3 / 0 | 0.0 | jet x3 | no |
| 0.17 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.097 | 80 / 0 / 0 | 2.1 | - | no |
| 0.17 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.076 | 66 / 0 / 0 | 4.6 | - | no |
| 0.17 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.050 | 49 / 0 / 0 | 3.5 | - | no |
| 0.17 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.019 | 22 / 0 / 0 | 22.0 | - | no |
| 0.17 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.015 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.17 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.051 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.17 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.089 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.17 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.129 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.17 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.129 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.18 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.012 | 14 / 0 / 0 | 15.7 | - | no |
| 0.18 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.043 | 50 / 0 / 0 | 7.7 | - | no |
| 0.18 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.071 | 63 / 0 / 0 | 18.2 | - | no |
| 0.18 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.095 | 78 / 0 / 0 | 4.2 | - | no |
| 0.18 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.114 | 90 / 0 / 0 | 2.6 | - | no |
| 0.18 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.127 | 98 / 0 / 0 | 0.7 | - | no |
| 0.18 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.135 | 103 / 3 / 0 | 0.0 | right_arm x3 | no |
| 0.18 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.137 | 104 / 0 / 0 | 2.1 | - | no |
| 0.18 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.132 | 101 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.18 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.122 | 94 / 5 / 0 | 0.0 | jet x5 | no |
| 0.18 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.105 | 84 / 0 / 0 | 2.2 | - | no |
| 0.18 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.084 | 71 / 0 / 0 | 4.6 | - | no |
| 0.18 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.058 | 55 / 0 / 0 | 5.6 | - | no |
| 0.18 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.028 | 32 / 0 / 0 | 14.8 | - | no |
| 0.18 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.006 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.18 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.042 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.18 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.080 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.18 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.119 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.18 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.119 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.19 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.016 | 20 / 0 / 0 | 12.2 | - | no |
| 0.19 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.048 | 54 / 0 / 0 | 5.9 | - | no |
| 0.19 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.076 | 66 / 0 / 0 | 14.0 | - | no |
| 0.19 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.100 | 82 / 0 / 0 | 4.4 | - | no |
| 0.19 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.119 | 94 / 0 / 0 | 3.0 | - | no |
| 0.19 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.133 | 103 / 0 / 0 | 0.9 | - | no |
| 0.19 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.141 | 108 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.19 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.144 | 109 / 0 / 0 | 2.3 | - | no |
| 0.19 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.139 | 106 / 6 / 0 | 0.1 | right_arm x6 | no |
| 0.19 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.130 | 99 / 5 / 0 | 0.0 | jet x5 | no |
| 0.19 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.113 | 89 / 0 / 0 | 2.3 | - | no |
| 0.19 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.092 | 77 / 0 / 0 | 4.8 | - | no |
| 0.19 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.066 | 61 / 0 / 0 | 1.8 | - | no |
| 0.19 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.037 | 38 / 0 / 0 | 9.9 | - | no |
| 0.19 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.003 | 3 / 0 / 0 | 42.0 | - | no |
| 0.19 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.033 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.19 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.071 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.19 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.110 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.19 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.110 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |


## Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)

The controller's ruling after the study: the gap stands at 0.5334 m and the jet moves. the dryer's arm upstream of the thrower and toward the jet (the other order, downstream, cannot hold a dryer upstream of the crossing: not tried). both arms face the base line's normal with the positive y component, toward the jet's axis line y = 1 (gen_throw_motion.rig_facing_deg: the yaw 90 - the angle; 180 for the line along y): the corrected rule after the review of 517b692 (the first version took the normal toward the outlet point, which flipped on the 45 deg line between s 0.22 and 0.23; every row here is evaluated under the corrected rule). The jet's cylinder is translated along its axis by s (the outlet at 0.675 + s; the x1.6 dryer's mouth on it); s scanned over 0.1-0.6 m, the base line's angle over 0-90 deg (in 5 deg); the thrower's base first at the study's best. the smallest s at which some pair meets every rule, refined to 0.01 m; at that s the largest smallest joint margin over the four throws' arm margins and the left arm's. 4736 s on the CPU.

**The facing corrected (the review of 517b692).** The first version of this scan faced both arms along the base line's normal toward the outlet POINT (0.675 + s, 1); on a line that the outlet point lies on the thrower's side of, that normal is the -y one and turned the arms away from the jet (on the 45 deg line it flipped between s 0.22 and 0.23, so the 45 deg rows at s 0.20-0.22 were never tried at the yaw 45). The ruled facing is the line's normal with the positive y component, toward the jet's axis line y = 1 (gen_throw_motion.rig_facing_deg: the yaw 90 - the angle, 180 for the line along y); every row of this section is evaluated under it (the scan rerun whole, no row of the first version kept). The rows the correction turned: the line 40 deg at s 0.10 (the yaw 50, the first version's 230); the line 45 deg at s 0.10-0.20 (3 rows) (the yaw 45, the first version's 225); the line 50 deg at s 0.10-0.30 (5 rows) (the yaw 40, the first version's 220); the line 55 deg at s 0.10-0.40 (7 rows) (the yaw 35, the first version's 215); the line 60 deg at s 0.10-0.45 (8 rows) (the yaw 30, the first version's 210); the line 65 deg at s 0.10-0.50 (9 rows) (the yaw 25, the first version's 205); the line 70 deg at s 0.10-0.60 (11 rows) (the yaw 20, the first version's 200); the line 75 deg at s 0.10-0.60 (11 rows) (the yaw 15, the first version's 195); the line 80 deg at s 0.10-0.60 (11 rows) (the yaw 10, the first version's 190); the line 85 deg at s 0.10-0.60 (11 rows) (the yaw 5, the first version's 185). Of them 1 meet every rule now: s 0.20 at 45 deg (the smallest margin 10.3 deg).

**The first solving s of this information scan (not the placement; the ruling takes the smallest s of all, above):** s = 0.20 m (the outlet at x = 0.875 m, the plume 1.09 m from the outlet at the crossing), the line 45 deg from the x edge, both arms facing the yaw 45.0 deg; the thrower at (1.50, 0.40, 0.40), the dryer's arm at (1.1228, 0.7772, 0.40); the smallest joint margin 10.3 deg (the thrower's 17.3; the left arm's 10.3, the grasp (-1, -20, 0.025), 4 fingers on the handle, the right arm's path 0.200 m, the jet 0.191 m, the arm 0.030 m from the dryer).

The four throws at the chosen facing (the keep-outs against the shifted outlet):

| throw | arm margin (deg) | arm to the axis until / after t_r (m) | hand after t_r (m) | dryer x1.6 (m) | elbow (m) |
| --- | --- | --- | --- | --- | --- |
| rig_h093 | 17.3 (arm4) | 0.300 / 0.230 | 0.065 | 0.344 | 0.098 |
| rig_h097 | 25.1 (arm4) | 0.289 / 0.211 | 0.052 | 0.336 | 0.074 |
| rig_h100 | 26.5 (arm3) | 0.283 / 0.200 | 0.047 | 0.331 | 0.035 |
| rig_h106 | 26.5 (arm3) | 0.281 / 0.181 | 0.037 | 0.327 | 0.035 |

### The thrower at (1.50, 0.40, 0.40): the pairs tried (the first solving s 0.20 m, refined to 0.20 m)

| s (m) | angle (deg) | yaw (deg) | left base (m) | the four throws: smallest margin, feasible | left reach margin (m) | grasps solved / reaching / feasible | wrist miss (mm) | what fails | feasible, smallest margin |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.10 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | -0.026 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.003 | 4 / 0 / 0 | 19.8 | - | no |
| 0.10 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.029 | 40 / 0 / 0 | 7.1 | - | no |
| 0.10 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.051 | 50 / 0 / 0 | 8.5 | - | no |
| 0.10 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.066 | 60 / 0 / 0 | 13.2 | - | no |
| 0.10 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.077 | 67 / 0 / 0 | 14.4 | - | no |
| 0.10 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.082 | 70 / 0 / 0 | 7.8 | - | no |
| 0.10 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.080 | 69 / 0 / 0 | 13.5 | - | no |
| 0.10 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.073 | 64 / 0 / 0 | 7.6 | - | no |
| 0.10 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.059 | 56 / 0 / 0 | 8.1 | - | no |
| 0.10 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.040 | 42 / 0 / 0 | 11.8 | - | no |
| 0.10 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.017 | 20 / 0 / 0 | 17.3 | - | no |
| 0.10 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | -0.011 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | -0.043 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.077 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.115 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.154 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.194 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.10 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.194 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | -0.002 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.029 | 39 / 0 / 0 | 1.0 | - | no |
| 0.15 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.056 | 55 / 0 / 0 | 14.8 | - | no |
| 0.15 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.079 | 69 / 0 / 0 | 15.6 | - | no |
| 0.15 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.097 | 79 / 0 / 0 | 4.3 | - | no |
| 0.15 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.109 | 87 / 1 / 0 | 0.0 | right_arm x1 | no |
| 0.15 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.116 | 91 / 0 / 0 | 2.2 | - | no |
| 0.15 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.116 | 91 / 0 / 0 | 1.5 | - | no |
| 0.15 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.111 | 88 / 3 / 0 | 0.0 | right_arm x3 | no |
| 0.15 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.099 | 81 / 2 / 0 | 0.0 | jet x2 | no |
| 0.15 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.081 | 70 / 0 / 0 | 10.6 | - | no |
| 0.15 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.059 | 54 / 0 / 0 | 2.9 | - | no |
| 0.15 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.032 | 35 / 0 / 0 | 9.1 | - | no |
| 0.15 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.002 | 1 / 0 / 0 | 306.8 | - | no |
| 0.15 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | -0.032 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.069 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.107 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.147 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.15 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.147 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.020 | 27 / 0 / 0 | 9.0 | - | no |
| 0.20 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.052 | 57 / 0 / 0 | 14.6 | - | no |
| 0.20 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.080 | 69 / 0 / 0 | 10.3 | - | no |
| 0.20 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.104 | 85 / 0 / 0 | 9.7 | - | no |
| 0.20 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.125 | 97 / 0 / 0 | 4.1 | - | no |
| 0.20 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.139 | 106 / 0 / 0 | 1.2 | - | no |
| 0.20 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.148 | 111 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.20 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.150 | 113 / 0 / 0 | 2.9 | - | no |
| 0.20 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.146 | 110 / 4 / 0 | 0.3 | right_arm x4 | no |
| 0.20 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.137 | 104 / 8 / 2 | 0.0 | jet x6 | YES, 10.3 |
| 0.20 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.121 | 95 / 0 / 0 | 2.4 | - | no |
| 0.20 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.100 | 80 / 0 / 0 | 3.3 | - | no |
| 0.20 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.075 | 65 / 0 / 0 | 5.7 | - | no |
| 0.20 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.045 | 46 / 0 / 0 | 8.3 | - | no |
| 0.20 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.012 | 14 / 0 / 0 | 31.7 | - | no |
| 0.20 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | -0.024 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.062 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.101 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.20 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.101 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.25 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.039 | 47 / 0 / 0 | 0.5 | - | no |
| 0.25 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.071 | 66 / 0 / 0 | 13.0 | - | no |
| 0.25 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.102 | 83 / 0 / 0 | 7.4 | - | no |
| 0.25 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.128 | 97 / 0 / 0 | 1.5 | - | no |
| 0.25 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.149 | 106 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.25 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.166 | 116 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.25 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.176 | 122 / 3 / 0 | 0.2 | right_arm x3 | no |
| 0.25 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.181 | 126 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.25 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.180 | 129 / 0 / 0 | 1.2 | - | no |
| 0.25 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.173 | 128 / 11 / 5 | 0.0 | right_arm x6 | YES, 1.1 |
| 0.25 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.159 | 119 / 0 / 0 | 3.0 | - | no |
| 0.25 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.140 | 106 / 0 / 0 | 0.8 | - | no |
| 0.25 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.116 | 90 / 0 / 0 | 4.3 | - | no |
| 0.25 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.088 | 74 / 0 / 0 | 3.7 | - | no |
| 0.25 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.056 | 53 / 0 / 0 | 3.9 | - | no |
| 0.25 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.021 | 24 / 0 / 0 | 26.7 | - | no |
| 0.25 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | -0.017 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.25 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.055 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.25 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.055 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.30 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.054 | 60 / 0 / 0 | 9.6 | - | no |
| 0.30 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.088 | 75 / 0 / 0 | 13.5 | - | no |
| 0.30 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.119 | 90 / 0 / 0 | 7.0 | - | no |
| 0.30 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.147 | 102 / 2 / 0 | 0.0 | right_arm x2 | no |
| 0.30 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.170 | 112 / 2 / 0 | 0.0 | right_arm x2 | no |
| 0.30 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.189 | 123 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.30 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.202 | 133 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.30 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.209 | 141 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.30 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.211 | 144 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.30 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.205 | 143 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.30 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.195 | 138 / 0 / 0 | 3.4 | - | no |
| 0.30 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.177 | 132 / 0 / 0 | 9.3 | - | no |
| 0.30 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.155 | 116 / 0 / 0 | 1.1 | - | no |
| 0.30 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.129 | 99 / 0 / 0 | 6.5 | - | no |
| 0.30 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.098 | 81 / 0 / 0 | 6.4 | - | no |
| 0.30 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.064 | 60 / 0 / 0 | 7.7 | - | no |
| 0.30 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.028 | 32 / 0 / 0 | 325.4 | - | no |
| 0.30 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | -0.010 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.30 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | -0.009 | - | - | every wrist frame of the grasp beyond the shoulder's reach:  | no |
| 0.35 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.066 | 68 / 0 / 0 | 17.8 | - | no |
| 0.35 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.101 | 81 / 0 / 0 | 16.5 | - | no |
| 0.35 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.133 | 93 / 0 / 0 | 2.1 | - | no |
| 0.35 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.162 | 105 / 2 / 0 | 0.2 | right_arm x2 | no |
| 0.35 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.187 | 119 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.35 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.208 | 138 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.35 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.224 | 154 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.35 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.234 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.35 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.238 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.35 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.236 | 156 / 1 / 0 | 0.5 | right_arm x1 | no |
| 0.35 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.227 | 156 / 2 / 0 | 0.6 | right_arm x2 | no |
| 0.35 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.213 | 151 / 0 / 0 | 31.4 | - | no |
| 0.35 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.193 | 141 / 0 / 0 | 18.4 | - | no |
| 0.35 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.168 | 125 / 0 / 0 | 8.1 | - | no |
| 0.35 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.139 | 106 / 0 / 0 | 295.8 | - | no |
| 0.35 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.106 | 84 / 0 / 0 | 295.5 | - | no |
| 0.35 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.071 | 64 / 0 / 0 | 292.4 | - | no |
| 0.35 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.034 | 38 / 0 / 0 | 276.5 | - | no |
| 0.35 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.035 | 40 / 0 / 0 | 8.1 | - | no |
| 0.40 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.075 | 73 / 0 / 0 | 8.3 | - | no |
| 0.40 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.110 | 81 / 0 / 0 | 7.1 | - | no |
| 0.40 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.143 | 94 / 1 / 0 | 0.7 | right_arm x1 | no |
| 0.40 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.174 | 109 / 3 / 0 | 0.0 | right_arm x3 | no |
| 0.40 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.200 | 127 / 4 / 0 | 0.0 | right_arm x4 | no |
| 0.40 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.223 | 155 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.40 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.241 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.40 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.254 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.40 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.261 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.40 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.262 | 156 / 0 / 0 | 3.1 | - | no |
| 0.40 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.256 | 156 / 5 / 0 | 0.0 | right_arm x5 | no |
| 0.40 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.245 | 156 / 0 / 0 | 50.6 | - | no |
| 0.40 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.228 | 156 / 0 / 0 | 37.1 | - | no |
| 0.40 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.205 | 149 / 0 / 0 | 31.0 | - | no |
| 0.40 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.178 | 132 / 0 / 0 | 256.7 | - | no |
| 0.40 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.147 | 110 / 0 / 0 | 265.3 | - | no |
| 0.40 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.114 | 89 / 0 / 0 | 265.4 | - | no |
| 0.40 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.077 | 68 / 0 / 0 | 249.0 | - | no |
| 0.40 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.079 | 69 / 1 / 0 | 0.8 | jet x1 | no |
| 0.45 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.080 | 76 / 0 / 0 | 7.2 | - | no |
| 0.45 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.116 | 81 / 0 / 0 | 3.8 | - | no |
| 0.45 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.149 | 94 / 0 / 0 | 2.0 | - | no |
| 0.45 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.180 | 110 / 2 / 0 | 0.2 | right_arm x2 | no |
| 0.45 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.209 | 143 / 12 / 0 | 0.0 | right_arm x12 | no |
| 0.45 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.233 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.45 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.254 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.45 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.269 | 156 / 10 / 0 | 0.0 | right_arm x10 | no |
| 0.45 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.279 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.45 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.283 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.45 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.282 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.45 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.274 | 156 / 0 / 0 | 4.1 | - | no |
| 0.45 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.260 | 156 / 3 / 0 | 0.0 | jet x1, right_arm x3 | no |
| 0.45 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.239 | 156 / 0 / 0 | 44.3 | - | no |
| 0.45 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.215 | 154 / 0 / 0 | 217.5 | - | no |
| 0.45 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.187 | 140 / 0 / 0 | 228.8 | - | no |
| 0.45 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.154 | 116 / 0 / 0 | 228.3 | - | no |
| 0.45 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.119 | 93 / 0 / 0 | 219.9 | - | no |
| 0.45 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.122 | 95 / 3 / 2 | 0.0 | jet x1 | YES, 12.5 |
| 0.50 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.081 | 75 / 0 / 0 | 9.7 | - | no |
| 0.50 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.117 | 80 / 0 / 0 | 1.8 | - | no |
| 0.50 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.151 | 93 / 1 / 0 | 0.9 | right_arm x1 | no |
| 0.50 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.183 | 111 / 4 / 0 | 0.0 | right_arm x4 | no |
| 0.50 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.213 | 152 / 7 / 0 | 0.0 | right_arm x7 | no |
| 0.50 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.239 | 156 / 18 / 0 | 0.0 | right_arm x18 | no |
| 0.50 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.261 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.50 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.279 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.50 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.292 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.50 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.300 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.50 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.301 | 156 / 0 / 0 | 1.7 | - | no |
| 0.50 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.297 | 156 / 0 / 0 | 6.2 | - | no |
| 0.50 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.287 | 156 / 3 / 0 | 0.4 | right_arm x3 | no |
| 0.50 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.271 | 156 / 0 / 0 | 65.5 | - | no |
| 0.50 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.249 | 156 / 0 / 0 | 32.4 | - | no |
| 0.50 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.223 | 156 / 0 / 0 | 192.5 | - | no |
| 0.50 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.193 | 144 / 0 / 0 | 195.6 | - | no |
| 0.50 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.160 | 120 / 0 / 0 | 191.4 | - | no |
| 0.50 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.163 | 122 / 0 / 0 | 2.7 | - | no |
| 0.55 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.079 | 71 / 0 / 0 | 7.1 | - | no |
| 0.55 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.115 | 78 / 0 / 0 | 8.1 | - | no |
| 0.55 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.149 | 89 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.55 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.182 | 109 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.55 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.212 | 155 / 10 / 0 | 0.0 | right_arm x10 | no |
| 0.55 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.240 | 156 / 14 / 0 | 0.0 | right_arm x14 | no |
| 0.55 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.263 | 156 / 19 / 0 | 0.0 | right_arm x19 | no |
| 0.55 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.284 | 156 / 12 / 0 | 0.0 | right_arm x12 | no |
| 0.55 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.299 | 156 / 11 / 0 | 0.0 | right_arm x11 | no |
| 0.55 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.310 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.55 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.316 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.55 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.316 | 156 / 2 / 0 | 0.8 | right_arm x2 | no |
| 0.55 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.310 | 156 / 0 / 0 | 1.0 | - | no |
| 0.55 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.298 | 156 / 0 / 0 | 36.3 | - | no |
| 0.55 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.280 | 156 / 0 / 0 | 51.3 | - | no |
| 0.55 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.257 | 156 / 0 / 0 | 156.1 | - | no |
| 0.55 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.230 | 156 / 0 / 0 | 160.7 | - | no |
| 0.55 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.199 | 147 / 0 / 0 | 165.6 | - | no |
| 0.55 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.202 | 154 / 2 / 0 | 0.0 | jet x2, right_arm x2 | no |
| 0.60 | 0 | 90.0 | (0.967, 0.400) | 17.3, yes | +0.073 | 66 / 0 / 0 | 17.5 | - | no |
| 0.60 | 5 | 85.0 | (0.969, 0.446) | 17.3, yes | +0.108 | 77 / 0 / 0 | 2.2 | - | no |
| 0.60 | 10 | 80.0 | (0.975, 0.493) | 17.3, yes | +0.143 | 85 / 2 / 0 | 0.0 | right_arm x2 | no |
| 0.60 | 15 | 75.0 | (0.985, 0.538) | 17.3, yes | +0.176 | 104 / 7 / 0 | 0.0 | right_arm x7 | no |
| 0.60 | 20 | 70.0 | (0.999, 0.582) | 17.3, yes | +0.207 | 153 / 11 / 0 | 0.0 | right_arm x11 | no |
| 0.60 | 25 | 65.0 | (1.017, 0.625) | 17.3, yes | +0.236 | 156 / 12 / 0 | 0.0 | right_arm x12 | no |
| 0.60 | 30 | 60.0 | (1.038, 0.667) | 17.3, yes | +0.261 | 156 / 16 / 0 | 0.0 | right_arm x16 | no |
| 0.60 | 35 | 55.0 | (1.063, 0.706) | 17.3, yes | +0.283 | 156 / 18 / 0 | 0.0 | right_arm x18 | no |
| 0.60 | 40 | 50.0 | (1.091, 0.743) | 17.3, yes | +0.301 | 156 / 18 / 0 | 0.0 | right_arm x18 | no |
| 0.60 | 45 | 45.0 | (1.123, 0.777) | 17.3, yes | +0.315 | 156 / 14 / 0 | 0.0 | right_arm x14 | no |
| 0.60 | 50 | 40.0 | (1.157, 0.809) | 17.3, yes | +0.324 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.60 | 55 | 35.0 | (1.194, 0.837) | 17.3, yes | +0.328 | 156 / 6 / 0 | 0.0 | right_arm x6 | no |
| 0.60 | 60 | 30.0 | (1.233, 0.862) | 17.3, yes | +0.327 | 156 / 0 / 0 | 1.7 | - | no |
| 0.60 | 65 | 25.0 | (1.275, 0.883) | 17.3, yes | +0.320 | 156 / 0 / 0 | 63.9 | - | no |
| 0.60 | 70 | 20.0 | (1.318, 0.901) | 17.3, yes | +0.306 | 156 / 0 / 0 | 36.0 | - | no |
| 0.60 | 75 | 15.0 | (1.362, 0.915) | 17.3, yes | +0.287 | 156 / 0 / 0 | 41.9 | - | no |
| 0.60 | 80 | 10.0 | (1.407, 0.925) | 17.3, yes | +0.263 | 156 / 0 / 0 | 126.6 | - | no |
| 0.60 | 85 | 5.0 | (1.454, 0.931) | 17.3, yes | +0.235 | 156 / 0 / 0 | 136.7 | - | no |
| 0.60 | 90 | 180.0 | (1.500, 0.933) | 17.3, yes | +0.239 | 156 / 0 / 0 | 0.4 | - | no |


## The margin scan (R30)

The controller's ruling on the hand-back's concern (the dryer's arm's margin 2.8 deg at s = 0.24): s 0.2-0.3 m in 0.01, the line's angle 30-60 deg in 5 (the facing the line's +y normal toward the jet's axis, 90 - the angle: the rule as the review of 517b692 corrected it; the scan ran whole under it, the slices begun under the first version's rule - the normal toward the outlet point, which turned the arms away from the jet on the lines of 50 deg and more and on the 45 deg line below s 0.23 - were stopped and none of their rows is here), three families: (1) the R26 window's 12 thrower bases at their own level, the dryer's arm on the table; (2) the pair on a common plate under both bases (the throws re-solved at the raised base, rig_h106's 0.06 m block on the plate); (3) the dryer's arm alone on a block at the thrower (1.50, 0.40, 0.40). the smallest s at which the smallest margin over both arms is >= 10 deg; among ties the largest smallest margin; among equal margins the family 2 over 3 over 1; none: the largest smallest margin if it exceeds the built 2.8 deg by 5 deg, else the built placement stands. the THROWER's arm and hand from the x1.6 dryer's mesh measured exactly at the largest s and bounded from below at the others by the shift's difference (the distance is 1-Lipschitz in the shift; the thrower's base and throws do not move with s); the dryer's arm is measured exactly at every s against the shifted mesh. the row's left margin is the best feasible grasp's: the largest joint margin over the grasps of the row that keep every clearance (left_best_margin), not pose_dryer_arm.choose's pick (the most fingers on the slim part, then the margin rounded to whole degrees, then the nearest to roll -10 and slide 0.055), which the built pose takes and which can be another grasp of the same row. 39534 s on the CPU.

**Decision:** a pair reaches 10 deg: the smallest such s 0.20 m.

**The ruling (R31).** The two s = 0.20 m rows are a tie and the tie goes to the unmoved thrower: on the scan's grid (5 deg in the angle, 2 cm in the base, 1 cm in s) smallest margins within tie_deg of each other are a tie (one grid step moves them 1.6-2.5 deg), so R30 (b)'s second key does not separate them; the family preference decides, and within family 1 the thrower unmoved at its own level stands before a moved one. The rule's pick (the thrower (1.48, 0.37) at 50 deg, 10.5 deg) is the row above; the pair stands at s = 0.20 m (the cylinder (0.80, 1, 1), the outlet x 0.875, the plume 1.09 m to the crossing), the thrower (1.50, 0.40, 0.40) on the table yawed 45 (rig_h106 on its 0.06 m block as in phase 2; no block at h093/h097/h100), the line 45 deg, the dryer's arm 0.5334 m along it at (1.1228292429, 0.7771707571, 0.40) yawed 45, the table y 0.2-1.7 (R29 (g) at this base). The built row: family 1, s = 0.20 m, the line 45 deg, both arms facing the yaw 45.0 deg; the thrower at (1.50, 0.40, 0.40) (its level 0 m, rig_h106's block 0.06 m), the dryer's arm at (1.1228, 0.7772, 0.40); the smallest joint margin 10.3 deg (the thrower's 17.3, the left arm's 10.3 - the best feasible grasp's, the scan's rule; the built pose takes pose_dryer_arm.choose's grasp, which may differ - with the grasp (-1, -20, 0.015), 3 fingers on the handle, the right arm's path 0.196 m, the jet 0.178 m, the arm 0.030 m from the dryer, the elbow -0.104 m against the shoulder-wrist line); the gap to the rule's pick 0.19 deg, within the tie's 1. The reasons, in this order: (1) the thrower stays at the R26 best (1.50, 0.40) on the table - the window's best-margin base, 0.6 / 3.0 cm from the crossing scan's own (1.506, 0.430) at yaw 110, the first joint carrying the yaw 45 - with the margins 17.3/25.1/26.5/26.5 (the rule's pick moved it 2 / 3 cm further and onto a 0.05 m block, its margin 10.5 deg at the hold); the throw's record is the scan's (R27), the base the window's; (2) no block under the thrower at three depths (the bench's one level kept, but for h106's inherited 0.06 m block); (3) the R29 and R30 sections then name one placement. The dryer's arm's 10.3 deg meets R30's bar and is accepted as it is, elbow-down or not (S5's rules bound neither).

**The placement (R30):** family 1 (R26 base (1.48, 0.37) on a 0.05 m block): s = 0.20 m (the outlet at x = 0.875 m, the plume 1.09 m from the outlet at the crossing), the line 50 deg from the x edge, both arms facing the yaw 40.0 deg; the thrower at (1.48, 0.37, 0.45) (its level 0.05 m, rig_h106's block 0.11 m), the dryer's arm at (1.1371, 0.7786, 0.40) (plate 0 m, its block 0 m); the smallest joint margin 10.5 deg (the thrower's 10.5, the left arm's 11.7 - the best feasible grasp's, the scan's rule - with the grasp (-1, -30, 0.025), 4 fingers on the handle, the right arm's path 0.202 m, the jet 0.172 m, the arm 0.030 m from the dryer).

Every feasible pair of the scan (the smallest margin over both arms):

| family | s (m) | angle (deg) | yaw (deg) | thrower base (m) | left base (m) | thrower margin (deg) | left margin (deg; the best feasible grasp's) | smallest (deg) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0.23 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 14.2 | 12.6 |
| 1 | 0.21 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 14.2 | 12.1 |
| 1 | 0.22 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 11.7 | 11.7 |
| 1 | 0.24 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 11.7 | 11.7 |
| 1 | 0.20 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 11.7 | 10.5 |
| 1 | 0.20 | 45 | 45.0 | (1.50, 0.40, 0.40) | (1.1228, 0.7772, 0.40) | 17.3 | 10.3 | 10.3 |
| 1 | 0.22 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 9.4 | 9.4 |
| 1 | 0.24 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 9.4 | 9.4 |
| 1 | 0.26 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 9.4 | 9.4 |
| 1 | 0.21 | 45 | 45.0 | (1.50, 0.40, 0.40) | (1.1228, 0.7772, 0.40) | 17.3 | 7.8 | 7.8 |
| 1 | 0.23 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 7.0 | 7.0 |
| 1 | 0.25 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 7.0 | 7.0 |
| 1 | 0.27 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 7.0 | 7.0 |
| 1 | 0.24 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 4.1 | 4.1 |
| 1 | 0.26 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 4.1 | 4.1 |
| 1 | 0.28 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 4.1 | 4.1 |
| 1 | 0.25 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 3.4 | 3.4 |
| 1 | 0.27 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 3.4 | 3.4 |
| 1 | 0.29 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 3.4 | 3.4 |
| 1 | 0.24 | 45 | 45.0 | (1.50, 0.40, 0.40) | (1.1228, 0.7772, 0.40) | 17.3 | 2.8 | 2.8 |
| 1 | 0.26 | 50 | 40.0 | (1.48, 0.37, 0.45) | (1.1371, 0.7786, 0.40) | 10.5 | 1.7 | 1.7 |
| 1 | 0.28 | 50 | 40.0 | (1.50, 0.37, 0.45) | (1.1571, 0.7786, 0.40) | 12.1 | 1.7 | 1.7 |
| 1 | 0.30 | 50 | 40.0 | (1.52, 0.37, 0.45) | (1.1771, 0.7786, 0.40) | 12.6 | 1.7 | 1.7 |
| 1 | 0.29 | 60 | 30.0 | (1.52, 0.39, 0.45) | (1.2533, 0.8519, 0.40) | 11.2 | 1.1 | 1.1 |
| 1 | 0.29 | 55 | 35.0 | (1.54, 0.41, 0.45) | (1.2341, 0.8469, 0.40) | 10.3 | 1.1 | 1.1 |
| 1 | 0.30 | 60 | 30.0 | (1.52, 0.39, 0.45) | (1.2533, 0.8519, 0.40) | 11.2 | 1.1 | 1.1 |
| 1 | 0.21 | 55 | 35.0 | (1.48, 0.42, 0.40) | (1.1741, 0.8569, 0.40) | 11.7 | 1.1 | 1.1 |
| 1 | 0.22 | 55 | 35.0 | (1.48, 0.42, 0.40) | (1.1741, 0.8569, 0.40) | 11.7 | 1.1 | 1.1 |
| 1 | 0.23 | 55 | 35.0 | (1.50, 0.42, 0.40) | (1.1941, 0.8569, 0.40) | 14.0 | 1.1 | 1.1 |
| 1 | 0.23 | 55 | 35.0 | (1.48, 0.42, 0.40) | (1.1741, 0.8569, 0.40) | 11.7 | 1.1 | 1.1 |
| 1 | 0.24 | 55 | 35.0 | (1.50, 0.42, 0.40) | (1.1941, 0.8569, 0.40) | 14.0 | 1.1 | 1.1 |
| 1 | 0.24 | 55 | 35.0 | (1.48, 0.42, 0.40) | (1.1741, 0.8569, 0.40) | 11.7 | 1.1 | 1.1 |
| 1 | 0.25 | 45 | 45.0 | (1.50, 0.40, 0.40) | (1.1228, 0.7772, 0.40) | 17.3 | 1.1 | 1.1 |
| 1 | 0.25 | 55 | 35.0 | (1.50, 0.42, 0.40) | (1.1941, 0.8569, 0.40) | 14.0 | 1.1 | 1.1 |
| 1 | 0.25 | 55 | 35.0 | (1.48, 0.42, 0.40) | (1.1741, 0.8569, 0.40) | 11.7 | 1.1 | 1.1 |
| 1 | 0.26 | 55 | 35.0 | (1.50, 0.42, 0.40) | (1.1941, 0.8569, 0.40) | 14.0 | 1.1 | 1.1 |
| 1 | 0.27 | 55 | 35.0 | (1.50, 0.42, 0.40) | (1.1941, 0.8569, 0.40) | 14.0 | 1.1 | 1.1 |
| 1 | 0.28 | 50 | 40.0 | (1.50, 0.35, 0.45) | (1.1571, 0.7586, 0.40) | 13.3 | 1.1 | 1.1 |
| 1 | 0.30 | 50 | 40.0 | (1.52, 0.35, 0.45) | (1.1771, 0.7586, 0.40) | 13.6 | 1.1 | 1.1 |

Per family member: the best smallest margin, and the nearest miss among the failing pairs:

| family | member | the four throws at yaw 90 (arm margins) | best smallest margin (deg) | nearest miss |
| --- | --- | --- | --- | --- |
| 1 | R26 base (1.50, 0.40) on the table | 17.3/25.1/26.5/26.5 | 10.3 | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.50, 0.42) on the table | 14.0/21.8/28.1/28.1 | 1.1 | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.52, 0.35) on a 0.05 m block | 13.6/23.3/30.1/30.1 | 1.1 | s 0.30 angle 40: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.50, 0.35) on a 0.05 m block | 13.3/22.8/27.6/27.6 | 1.1 | s 0.30 angle 40: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.52, 0.37) on a 0.05 m block | 12.6/22.0/28.8/28.8 | 12.6 | s 0.29 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.50, 0.37) on a 0.05 m block | 12.1/20.1/25.8/25.8 | 12.1 | s 0.30 angle 40: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.54, 0.39) on a 0.05 m block | 11.7/21.1/19.5/19.5 | - | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.48, 0.42) on the table | 11.7/19.5/25.7/25.7 | 1.1 | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.52, 0.39) on a 0.05 m block | 11.2/19.9/25.6/25.6 | 1.1 | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.50, 0.44) on the table | 10.6/18.3/24.5/24.5 | - | s 0.30 angle 40: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.48, 0.37) on a 0.05 m block | 10.5/17.8/23.5/23.5 | 10.5 | s 0.30 angle 40: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 1 | R26 base (1.54, 0.41) on a 0.05 m block | 10.3/19.7/26.0/26.0 | 1.1 | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 2 | the pair on a 0.05 m plate at (1.50, 0.40) | 8.4/15.5/21.2/21.2 | - | - |
| 2 | the pair on a 0.10 m plate at (1.50, 0.40) | 1.1/6.7/11.9/11.9 | - | - |
| 3 | the dryer's arm on a 0.05 m block, the thrower at (1.50, 0.40, 0.40) | 17.3/25.1/26.5/26.5 | - | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 6} |
| 3 | the dryer's arm on a 0.10 m block, the thrower at (1.50, 0.40, 0.40) | 17.3/25.1/26.5/26.5 | - | s 0.30 angle 35: wrist miss 0.0 mm / 0.00 deg, fails {'right_arm': 8} |


## The grasp and the table (R32)

R32 (2026-11-03, (d) amended 22:55): the arm attached at the EDGE of the table (the hand demo's bench top turned to the base line, its near edge the line through the base plates' back edges, no rail plate); the hand's hold natural (the index toward the barrel, the thumb closed on the handle pointing up toward the barrel, the hand high); the dryer's arm's keep-out from the jet the plume's measured edge plus 0.05 m; the placement stands if a grasp meets every rule at the built row with the joint margin >= 10 deg, else the scans rerun with the natural family and reported first.

**The plume's edge (R32 (b)).** Measured in the crossing scan's h100 run (D:/Github/aero_solver/output/s8/cross/h100) at the frames [100, 120, 136, 160, 196] (t [0.5, 0.6, 0.68, 0.8, 0.98] s), the speed |u| below 1 m/s, scanning outward from the axis on 8 rays every 0.005 m; per station the largest ray, over the frames the largest (the envelope); the rig's curve is the scan's at x + 0.2 m. The dryer's arm's keep-out is the edge plus 0.05 m at each link vertex's x downstream of the outlet. The nearest link of the built pose: link4 at x = 0.875 m, 0.092 m from the axis; the edge there 0.035 m, the keep-out 0.085 m, the margin +0.007 m.

| x downstream of the outlet (m) | x in the scan's run (m) | x in the rig (m) | edge radius, the envelope (m) | frame 100 | frame 120 | frame 136 | frame 160 | frame 196 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0.00 | 0.675 | 0.875 | - | - | - | - | - | - |
| 0.05 | 0.725 | 0.925 | 0.035 | 0.030 | 0.030 | 0.030 | 0.030 | 0.035 |
| 0.10 | 0.775 | 0.975 | 0.040 | 0.040 | 0.040 | 0.040 | 0.040 | 0.040 |
| 0.15 | 0.825 | 1.025 | 0.050 | 0.045 | 0.045 | 0.045 | 0.050 | 0.045 |
| 0.20 | 0.875 | 1.075 | 0.055 | 0.055 | 0.045 | 0.050 | 0.055 | 0.055 |
| 0.25 | 0.925 | 1.125 | 0.065 | 0.060 | 0.060 | 0.065 | 0.065 | 0.060 |
| 0.30 | 0.975 | 1.175 | 0.075 | 0.075 | 0.065 | 0.075 | 0.065 | 0.070 |
| 0.35 | 1.025 | 1.225 | 0.080 | 0.075 | 0.075 | 0.070 | 0.080 | 0.075 |
| 0.40 | 1.075 | 1.275 | 0.085 | 0.080 | 0.085 | 0.070 | 0.075 | 0.075 |
| 0.45 | 1.125 | 1.325 | 0.080 | 0.080 | 0.080 | 0.080 | 0.080 | 0.080 |
| 0.50 | 1.175 | 1.375 | 0.090 | 0.085 | 0.075 | 0.090 | 0.090 | 0.085 |
| 0.55 | 1.225 | 1.425 | 0.090 | 0.080 | 0.090 | 0.080 | 0.090 | 0.090 |
| 0.60 | 1.275 | 1.475 | 0.090 | 0.080 | 0.090 | 0.080 | 0.080 | 0.080 |
| 0.65 | 1.325 | 1.525 | 0.090 | 0.080 | 0.080 | 0.090 | 0.090 | 0.090 |
| 0.70 | 1.375 | 1.575 | 0.095 | 0.090 | 0.090 | 0.090 | 0.095 | 0.090 |
| 0.75 | 1.425 | 1.625 | 0.095 | 0.095 | 0.090 | 0.090 | 0.095 | 0.095 |
| 0.80 | 1.475 | 1.675 | 0.100 | 0.095 | 0.090 | 0.090 | 0.095 | 0.100 |
| 0.85 | 1.525 | 1.725 | 0.095 | 0.095 | 0.095 | 0.090 | 0.095 | 0.095 |
| 0.90 | 1.575 | 1.775 | 0.095 | 0.095 | 0.095 | 0.090 | 0.095 | 0.095 |
| 0.95 | 1.625 | 1.825 | 0.115 | 0.095 | 0.095 | 0.095 | 0.090 | 0.115 |
| 1.00 | 1.675 | 1.875 | 0.135 | 0.095 | 0.095 | 0.135 | 0.090 | 0.115 |
| 1.05 | 1.725 | 1.925 | 0.135 | 0.095 | 0.135 | 0.135 | 0.135 | 0.115 |
| 1.10 | 1.775 | 1.975 | 0.135 | 0.095 | 0.135 | 0.135 | 0.135 | 0.135 |
| 1.15 | 1.825 | 2.025 | 0.135 | 0.095 | 0.135 | 0.135 | 0.135 | 0.135 |
| 1.20 | 1.875 | 2.075 | 0.135 | 0.095 | 0.135 | 0.135 | 0.135 | 0.135 |
| 1.25 | 1.925 | 2.125 | 0.135 | 0.090 | 0.135 | 0.135 | 0.135 | 0.135 |
| 1.30 | 1.975 | 2.175 | 0.135 | 0.045 | 0.135 | 0.135 | 0.135 | 0.135 |

**The grasp (R32 (a)).** ysign +1, roll 60 deg, slide 0.035 m, 4 fingers on the handle's slim part; the thumb's pad (thumb_DP) 1.08 mm from the handle (within 1.3 mm, not inside: True; its point at t = -0.062 m on the handle, 0.043 m from the barrel's axis), the thumb pointing along the handle toward the barrel with the component +0.37; the index finger 57.1 mm from the barrel, its knuckle at t = 0.005 m (the stout root ends at about -0.013 m: the hand as high as the root allows); the joint margin 21.2 deg (arm5), the elbow +0.149 m against the shoulder-wrist line, the hand 1.00 mm and the arm 30 mm from the dryer, the links 0.112 m from the four throws' paths, 81.5 mm above the table; the first joint 91.5 deg. The scan: 78 candidates (ysign +1 only), 9 with every clearance; polished in turn: roll 60 slide 0.035 (4 fingers, 21.2 deg): the thumb 1.08 mm, accepted.

**The placement (R32 (c)).** The built row stands: the natural grasp above meets every rule at s = 0.20 m, the line 45 deg, both arms yawed 45, with the joint margin 21.2 deg (>= 10); nothing moves and nothing was rescanned.

**The table (R32 (d), as the owner amended it).** The hand demo's bench top turned to the base line with the arms at its edge: 1.27 m along the line centred on the pair, 0.762 m across it in the facing direction from its near edge - the line through the back edges of the two base plates, 0.0350 m behind the base centres (the base link's mesh footprint: the left plate's back edge defines the edge, the right plate's is +0.0 mm off it, both from the base links' visual meshes, 0.200 m along the line by 0.070 m along the facing; the tolerance 0.001 m) - its corners (1.736, 0.115), (0.838, 1.013), (1.376, 1.552), (2.274, 0.654), 0.02 m thick with its top at z = 0.4063 m (the bases' level, the base mesh's underside, as before; no rail plate); the bases [1.5, 0.4, 0.4] and [1.1228292429, 0.7771707571, 0.4] on it, rig_h106's 0.06 m block on it; the base centres 0.0350 m from the near edge, 0.368 m from the table's ends along the line (the plates 0.333 m); the legs (0.04 m, inset 0.03 m at the turned corners, drawn only) at (1.736, 0.186), (2.204, 0.654), (0.908, 1.013), (1.376, 1.481).

The clearances against the bench, per throw (the bakes' records). Ruling R33: the carried plane's clearance from the left hand and arm before the release is >= 0.05 m in the rig stage, proven by the shell-only run's exact contact check (the plane never touches the left hand); S5's and phase 2's 0.10 m was a plausibility margin that the natural grasp's higher hand no longer leaves at h093 and h097 (bake_hand.PLANE_LEFT_MIN_RIG, the record's plane_until_release.required_m).

| throw | right arm / hand above the top (m) | flight over the top (m) at t_r + (s) | the footprint left at t_r + (s), the lowest vertex above the top then (m) | block: arm / flight (m) | left arm above the top (m) | left links to the axis: margin over the edge + 0.05 (m) at | left hand / arm to the dryer (m) | left to the right path (m) | left to the carried plane (m; >= 0.05, R33) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rig_h093 | 0.082 / 0.263 | 0.279 at 0.333 | 0.247, 0.367 | - | 0.082 | +0.010 at left_link4 x 0.883 (0.095 from the axis, the edge 0.035) | 0.0011 / 0.050 | 0.112 (pairs 0.112) | 0.0712 |
| rig_h097 | 0.082 / 0.303 | 0.305 at 0.340 | 0.247, 0.407 | - | 0.082 | +0.010 at left_link4 x 0.883 (0.095 from the axis, the edge 0.035) | 0.0011 / 0.050 | 0.117 (pairs 0.117) | 0.0902 |
| rig_h100 | 0.082 / 0.333 | 0.324 at 0.347 | 0.247, 0.437 | - | 0.082 | +0.010 at left_link4 x 0.883 (0.095 from the axis, the edge 0.035) | 0.0011 / 0.050 | 0.126 (pairs 0.126) | 0.1084 |
| rig_h106 | 0.142 / 0.393 | 0.361 at 0.360 | 0.247, 0.497 | 0.082 / 0.708 | 0.082 | +0.010 at left_link4 x 0.883 (0.095 from the axis, the edge 0.035) | 0.0011 / 0.050 | 0.150 (pairs 0.151) | 0.1500 |

