# FW-A3d-lite acceptance and measurement windows

Use the audited extended Earth world and the same 850 m northbound line at 45 m world-up for all three airspeeds. Keep A3c thresholds of cross-track RMS/max ≤6/15 m and altitude RMS/max ≤2/5 m, plus the native 22 m corridor and modeled validity guards. Require coherent ground velocity, ambient air velocity and pose. Retain genuine failures at their last valid boundary. Permit one 10 m/s light-profile fallback if E2 fails.

Use the complete A7 moving-tracking interval for each run with enough committed samples. The common comparison uses the intersection of complete successful intervals. If fewer than two flights succeed, report the comparison as unavailable. Publish the valid prefix for failed runs with enough samples and the exact initialization or terminal diagnostic otherwise.

Split intervals at 7 s (gust onset), 14 s (gust end), and 17 s (three seconds after gust end, over four translation response time constants). Use disjoint half-open intervals for pre-gust [0,7), gust and response [7,17), and sustained post-transient turbulence [17,end]. Retain the A7 time-aligned quaternion and position sampling at 15, 30 and 60 Hz. Use all valid pairs within each selected window.
