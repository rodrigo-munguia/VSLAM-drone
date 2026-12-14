# A4a acceptance thresholds

The thresholds below are those in the A4a brief, recorded after the interface smoke run and before the nominal campaign. The smoke run exposed a steady-speed shortfall, so the campaign uses bounded along-track integral correction within the profile speed ceiling.

| Stage | Cross-track or radial RMS | Maximum cross-track | Speed RMS | Altitude RMS | Heading RMS |
|---|---:|---:|---:|---:|---:|
| Settled straight | 0.5 m | Report | 0.5 m/s | 0.5 m | 3° |
| Settled orbit | 1 m | Report | 0.5 m/s | 0.5 m | 3° |
| Composite, all tracking ticks | 2 m | 5 m | 0.5 m/s | 0.5 m | 3° |

The acceleration phase ends after the reference ramp duration plus 0.5 s. Settled straight and orbit statistics begin 10 simulated seconds after the tracking phase begins to show steady behavior. Report full tracking-window statistics alongside settled results. Composite acceptance includes every tracking sample, including acquisition of cruise velocity and turns after the ramp. Each nominal mission must complete once with correct segment and lap progression, finite states, exclusive command ownership, and no unintended stops or sustained control saturation. Report minimum measured speed for each active composite interval, plus startup and terminal behavior separately.
