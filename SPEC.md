# Mother Ship - Hybrid UAV System Design Specification
## Military-Grade High-Endurance VTOL Strike Platform

---

## 1. Project Overview

### 1.1 Mission Profile
- **Platform Type**: Hybrid VTOL Fixed-Wing UAV with tilt-rotor transition
- **Primary Role**: Precision strike in contested/GPS-denied environments
- **Payload**: 3kg multi-sensor/multi-mission payload
- **Endurance**: >45 minutes mixed flight profile
- **Transit Speed**: >40 m/s (144 km/h)
- **Range**: >6 km
- **Operating Altitude**: 500-1000m AGL
- **Survivability**: Active evasion against small arms/interceptor fire

### 1.2 Reference Systems (Military Analogues)
| System | Inspiration | Key Features |
|--------|-------------|--------------|
| MQ-1 Predator | General layout | Long endurance, precision strike |
| Switchblade 600 | Evasion tactics | High-speed dive attack profiles |
| Coyote UAV | Tilt-rotor VTOL | Tilt-rotor transition mechanism |
| RQ-170 Sentinel | Stealth/shape | Low observability features |
| Orbital/Boosted Glider | Evasion maneuvers | Unpredictable projectile-like flight |

### 1.3 Operational Concept - "Ghost Dive" Attack Profile
```
Altitude Profile:
1000m ───────────┐  Phase 1: Transit (40+ m/s, wings level)
                  │
  800m ───────────┤  Phase 2: Descent initiation (deceptive)
                  │     - Nose-down 30°, decoys deployed
  600m ───────────┤
                  │  Phase 3: Critical decision point
                  │     - Target acquisition confirmed
  500m ───────────┼
                  │  Phase 4: Hyper-acceralation sprint
  400m ───────────┤     - Full throttle, erratic wiggle pattern
                  │     - Anti-intercept maneuvering
  200m ───────────┤
                  │
    0m ───────────┴── Target impact
```

### 1.4 Anti-Intercept Wiggle Pattern
- **Frequency**: 3-5 Hz lateral oscillation
- **Amplitude**: ±15m lateral displacement
- **Purpose**: Create unpredictable projectile profile against gun-line interceptors
- **Algorithm**: Lissajous-modulated sine waves with randomized phase offsets

---

## 2. Track 1: Mechanical & Structural Design

### 2.1 Airframe Specifications
| Parameter | Value | Notes |
|-----------|-------|-------|
| Wing Span | 1.8m | Compact for transport |
| Wing Area | 0.42 m² | Calculated for 3kg payload |
| Aspect Ratio | 7.7 | Trade-off: stability vs maneuverability |
| Fuselage Length | 1.2m | Tilt-rotor motor pod integration |
| Empty Weight | ~4.5kg | Carbon fiber 3K/6K composite |
| Max Takeoff | 8.5kg | Full fuel + payload |
| Wing Loading | 20.2 kg/m² | Cruise optimization |

### 2.2 Composite Layup Schedule
```
Wing Skin (Carbon Fiber 3K):
├── Layer 1: 0°/90° Biaxial @ 0° - 125g/m²
├── Layer 2: ±45° Biaxial - 125g/m²
├── Layer 3: 0°/90° Biaxial @ 90° - 125g/m²
├── Core: 5mm PMI Foam - 60g/m²
└── Finish: Epoxy resin coat

Fuselage (Carbon Fiber 6K):
├── Layer 1: ±45° Quasi-isotropic - 200g/m²
├── Layer 2: 0°/90° Unidirectional - 200g/m²
├── Layer 3: 0°/90° Unidirectional - 200g/m²
└── Core: 8mm Nomex honeycomb - 48g/m²
```

### 2.3 CFD Analysis Parameters
- **Velocity Range**: 15 m/s to 50 m/s
- **Angle of Attack**: -5° to +20°
- **Wind Angle**: 0° to 90° (for crosswind analysis)
- **Transition Phase**: 0° to 75° motor tilt
- **Grid Size**: ~2M cells (snappyHexMesh/OpenFOAM)
- **Turbulence Model**: k-ω SST

### 2.4 Structural Load Cases
| Load Case | Condition | Factor |
|-----------|-----------|--------|
| 5g Launch | Max acceleration | Safety Factor 2.5 |
| 8g Pull-up | Hard maneuver | Safety Factor 2.0 |
| 15 m/s Crosswind | Hover stability | Safety Factor 1.5 |
| Transition | Max aerodynamic stress | Safety Factor 2.0 |
| Crash | Emergency landing | Safety Factor 1.0 |

---

## 3. Track 2: Embedded Systems & Power Architecture

### 3.1 Power Distribution System Architecture
```
┌─────────────────────────────────────────────────────────────┐
│                    POWER DISTRIBUTION                        │
├─────────────────────────────────────────────────────────────┤
│                                                              │
│  ┌──────────┐    ┌──────────┐    ┌──────────┐              │
│  │  LiPo    │    │  12V Rail │    │  5V Rail  │              │
│  │  6S 5000mAh│──▶│  BEC     │──▶│  LDO      │              │
│  │  22.2V   │    │  10A      │    │  3A       │              │
│  └──────────┘    └──────────┘    └──────────┘              │
│       │               │               │                     │
│       │               │               │                     │
│       ▼               ▼               ▼                     │
│  ┌──────────────────────────────────────────────┐           │
│  │         EMI FILTERING STAGE                  │           │
│  │  ┌─────────────────────────────────────────┐ │           │
│  │  │ π-filter: 10μH + 470μF + 10μF ceramic  │ │           │
│  │  │ Toroidal CM choke: 2mH @ 100MHz        │ │           │
│  │  │ TVS diodes for transients              │ │           │
│  │  └─────────────────────────────────────────┘ │           │
│  └──────────────────────────────────────────────┘           │
│       │               │               │                     │
│       │               │               │                     │
│       ▼               ▼               ▼                     │
│  ┌──────────┐    ┌──────────┐    ┌──────────┐              │
│  │  ESC 1   │    │  ESC 2   │    │ Jetson   │              │
│  │ Tilt Motor│   │  Main    │    │  Nano    │              │
│  │  30A peak│    │  50A peak│    │  5V/4A   │              │
│  └──────────┘    └──────────┘    └──────────┘              │
│                                                              │
└─────────────────────────────────────────────────────────────┘
```

### 3.2 Motor Specifications (Military-Grade BLDC)
| Motor | Application | KV | Max Current | Weight |
|-------|-------------|-----|--------------|--------|
| T-Motor MN4014 | Main Propeller | 400 KV | 50A | 175g |
| T-Motor MN2806 | Tilt Mechanism | 900 KV | 30A | 85g |
| Hacker A50-16L | Redundant | 400 KV | 45A | 165g |

### 3.3 ESC Specifications
| Parameter | Value |
|-----------|-------|
| Continuous Current | 50A (main), 30A (tilt) |
| Peak Current | 80A (10s burst) |
| Input Voltage | 6S LiPo (18-25.2V) |
| Output Voltage | 0-22.2V variable |
| Switching Frequency | 32kHz |
| EMC Filtering | Integrated π-filter |
| Thermal Shutdown | 150°C junction |

### 3.4 Power Budget
| Component | Idle (W) | Cruise (W) | Peak (W) | % of Total |
|-----------|----------|------------|----------|------------|
| Jetson Nano | 5 | 8 | 12 | 15% |
| 4x ESC + Motors | 0 | 180 | 450 | 65% |
| RF Transceiver | 2 | 5 | 8 | 5% |
| IMU/GPS Module | 1 | 2 | 3 | 2% |
| Camera Array | 3 | 8 | 12 | 8% |
| Servos/Actuators | 0 | 5 | 15 | 3% |
| Lighting/Other | 1 | 2 | 3 | 2% |
| **TOTAL** | **12** | **210** | **503** | 100% |

### 3.5 EMC Design Requirements
- **SNR Target**: >20dB at 2.4/5.8 GHz during peak motor draw
- **EMI Mitigation**:
  - Motor leads: Shielded twisted pair with ferrite beads
  - ESC: Metal enclosure with conductive gaskets
  - Power rails: Multi-stage LC filtering
  - Ground plane: 4-layer PCB, full ground planes
- **Isolation**: Analog/digital ground separation at PCB level

---

## 4. Track 3: Flight Dynamics & Autonomy

### 4.1 Sensor Suite
| Sensor | Model | Purpose | Data Rate |
|--------|-------|---------|-----------|
| IMU | Pixhawk PMU7 | Primary attitude | 1kHz |
| Optical Flow | PMW3901 | Velocity estimation | 400Hz |
| Stereo Cameras | Intel RealSense D455 | VIO/Depth | 30fps |
| LiDAR | TF-Luna | Altitude (low level) | 20Hz |
| Magnetometer | IST8310 | Heading reference | 100Hz |
| Barometer | MS5611 | Altitude reference | 50Hz |
| GPS/GNSS | u-blox ZED-F9P | Primary (when available) | 10Hz |

### 4.2 VIO Pipeline Architecture
```
┌─────────────────────────────────────────────────────────────────┐
│                   VISUAL INERTIAL ODOMETRY                       │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│  ┌─────────────┐     ┌─────────────┐     ┌─────────────┐       │
│  │   IMU Data  │────▶│     EKF     │◀────│ Camera Feeds │       │
│  │   1000 Hz   │     │   FUSION    │     │   30 fps     │       │
│  └─────────────┘     │             │     └─────────────┘       │
│                      │  State Vec: │            │                │
│                      │  - Position │            ▼                │
│                      │  - Velocity │     ┌─────────────┐       │
│                      │  - Attitude  │     │  Optical    │       │
│                      │  - Biases    │     │   Flow      │       │
│                      │  - Scale     │     └─────────────┘       │
│                      └──────┬──────┘                            │
│                             │                                   │
│                             ▼                                   │
│                      ┌─────────────┐                           │
│                      │ Scale Drift │                           │
│                      │ Correction  │                           │
│                      │ (Barometer/ │                           │
│                      │  LiDAR)     │                           │
│                      └─────────────┘                           │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

### 4.3 EKF State Vector
```
State Vector (15 states):
┌────────────────────────────────────────┐
│ Position:    [x, y, z]          (3)    │
│ Velocity:    [vx, vy, vz]       (3)    │
│ Attitude:    [roll, pitch, yaw] (3)    │
│ Gyro Bias:   [bx, by, bz]       (3)    │
│ Accel Bias:  [ax, ay, az]       (3)    │
│ Scale Factor: [s]                (1)    │
└────────────────────────────────────────┘
```

### 4.4 Confidence Score Prioritization
| Sensor | Confidence Weight | Condition |
|--------|-------------------|-----------|
| GPS/GNSS | 1.0 | Available, healthy |
| LiDAR altitude | 0.95 | <100m AGL |
| Visual markers | 0.85 | Good texture detected |
| Optical flow | 0.7 | Low altitude |
| Barometer | 0.6 | Stable air mass |
| IMU propagate | 0.3 | Prediction only |
| Scale estimate | 0.5 | Fused estimate |

### 4.5 Scale Drift Correction at High Altitude
- **Problem**: Ground texture minimal >500m AGL
- **Solution**: Multi-hypothesis scale estimation
  - Barometric pressure → absolute altitude reference
  - LiDAR returns → ground plane fitting
  - Wind estimation → groundspeed correlation
  - Time-of-flight constraints → patrol pattern dead-reckoning

### 4.6 Covariance Drift Analysis
| Condition | Drift Rate | 6km Sortie Error |
|-----------|------------|-------------------|
| Ideal (all sensors) | 0.1 m/min | ~1.8m |
| GPS-denied, good VIO | 0.5 m/min | ~9m |
| High altitude (>500m) | 1.2 m/min | ~21.6m |
| Degraded (hazy) | 2.0 m/min | ~36m |
| Emergency (IMU only) | 5.0 m/min | ~90m |

---

## 5. Evasion & Attack Maneuvers

### 5.1 Anti-Intercept Wiggle Algorithm
```python
# Pseudo-random lateral oscillation pattern
# Creates unpredictable trajectory for gun-line engagement
def wiggle_pattern(t, phase_seed):
    # Lissajous curve with randomized harmonics
    fx = 3.5  # Hz lateral
    fy = 4.2  # Hz vertical
    phase_x = phase_seed * 0.7
    phase_y = phase_seed * 1.3

    lateral = 15 * sin(2*π*fx*t + phase_x) + 5*sin(2*π*2*fx*t)
    vertical = 8 * sin(2*π*fy*t + phase_y) + 3*sin(2*π*1.7*fy*t)

    return lateral, vertical
```

### 5.2 Ghost Dive Attack Sequence
```
Phase 1: INFILTRATION (0-100% range)
├── Cruise at 1000m
├── Wings level, minimal RCS profile
├── Passive RF listening
└── VIO navigation active

Phase 2:伪装 (DECEPTION) - Range <4km
├── Gradual descent 1000m → 600m
├── Nose-down 30° posture
├── Decoy flares/chaff deployed (optional)
└── ADS-B spoofing active (optional)

Phase 3: CRITICAL - Range <2km
├── Target lock confirmed
├── Rapid assessment: interceptors present?
└── If YES → Execute evasion

Phase 4: STRIKE - Range <1km
├── Dive angle: 70-80°
├── Speed: 50+ m/s (motor max)
├── Wiggle pattern active
├── Final heading correction via VIO
└── Impact
```

### 5.3 Evasion Response Matrix
| Threat | Response | Duration |
|--------|----------|----------|
| Single gun-line | Wiggle + altitude change | Until clear |
| Heat-seeker | Flare + sharp descent | 3-5 seconds |
| Networked AAA | Electronic warfare mode | Continuous |
| Fighter intercept | Dash + loiter + reassess | Tactical |
| Satellite detection | Immediate crash-land/foliage | Emergency |

---

## 6. Software Architecture

### 6.1 Onboard Computing (Jetson Nano)
```
┌─────────────────────────────────────────┐
│           JETSON NANO MODULE             │
├─────────────────────────────────────────┤
│                                         │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  │
│  │ ROS 2   │  │ GStreamer│  │ CUDA    │  │
│  │ Nodes   │  │ Pipeline│  │ Vision  │  │
│  └────┬────┘  └────┬────┘  └────┬────┘  │
│       │            │            │        │
│       └────────────┼────────────┘        │
│                    │                     │
│              ┌─────▼─────┐               │
│              │  EKF Core │               │
│              │  (VIO)    │               │
│              └─────┬─────┘               │
│                    │                     │
│       ┌────────────┼────────────┐        │
│       │            │            │        │
│  ┌────▼────┐  ┌────▼────┐  ┌────▼────┐  │
│  │Navigator│  │Maneuver │  │Comms    │  │
│  │ Planner │  │Executor │  │ Handler │  │
│  └─────────┘  └─────────┘  └─────────┘  │
│                                         │
└─────────────────────────────────────────┘
```

### 6.2 Communication Link
| Parameter | Specification |
|-----------|---------------|
| Primary Freq | 2.4 GHz (default) |
| Secondary Freq | 5.8 GHz (backup) |
| Encryption | AES-256 Military grade |
| Protocol | Custom TDMA (anti-jam) |
| Range | 10km+ LOS |
| Latency | <50ms |

---

## 7. Deliverables Summary

### Track 1: Mechanical
- [ ] Drag Polar plot (15-50 m/s)
- [ ] L/D ratio analysis
- [ ] Safety Factor map (5g launch)
- [ ] Transition phase CFD report
- [ ] Stall characteristics analysis

### Track 2: Embedded
- [ ] Complete schematics (Altium/KiCad)
- [ ] Component-level BOM with MTBF
- [ ] Power budget spreadsheet
- [ ] EMC design calculations
- [ ] Thermal analysis (ESC junction temps)

### Track 3: Autonomy
- [ ] EKF/C++ implementation
- [ ] Covariance matrix analysis
- [ ] VIO pipeline documentation
- [ ] Scale drift correction code
- [ ] 6km drift error prediction

---

## 8. Implementation Priority

### Phase 1: Foundation
1. Airframe CAD model
2. Motor/ESC selection
3. Basic EKF implementation

### Phase 2: Integration
1. VIO pipeline
2. Power distribution PCB
3. Transition mechanism

### Phase 3: Optimization
1. CFD refinement
2. Evasion algorithm tuning
3. EMC compliance testing

---

*Document Version: 1.0*
*Classification: UNCLASSIFIED // FOUO*
*Generated: 2026-03-28*
