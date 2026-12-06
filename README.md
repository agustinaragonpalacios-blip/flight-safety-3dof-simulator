# 3-DoF Launch Vehicle Flight Safety Simulator (MATLAB)

A standalone, modular **3-DoF atmospheric trajectory and Flight Safety analysis suite** written in base MATLAB (zero toolbox dependencies). Designed to model launch corridor containment, probabilistic impact dispersion footprints, and meteorological blast overpressure hazards for a generic small-launcher class operating from a coastal launch range.

---

## Key Capabilities

* **3-DoF Variable-Mass Atmospheric Propagator (`RK4`):** Integrates altitude-dependent gravity, simplified ISA atmosphere (`0–80+ km`), Mach-dependent aerodynamic drag $C_D(M)$, active TVC inertial gravity turn, and stochastic 3D wind turbulence (surface wind + tropopause jet + first-order Gauss-Markov gusts).
* **Real-Time IIP & Autonomous FTS (`AFTS`):** Evaluates both analytical vacuum and numerical 3-DoF atmospheric **Instantaneous Impact Points (IIP)** during powered flight, triggering an autonomous thrust termination with configurable actuation latency when cross-range IIP crosses the Flight Safety Limit (`FSL`).
* **Monte Carlo Dispersion & $3\sigma$ Footprints:** Propagates paired ensembles ($N = 200$) across simultaneous wind, $C_D$, thrust, $I_{sp}$, pointing, and FTS timing uncertainties, comparing intact thrust termination against high-drag fragmented debris drift with exact $\chi^2_2$ 95% and 99.73% ($3\sigma$) covariance ellipses.
* **2D Acoustic Ray Tracing & Blast Overpressure:** Integrates Hamilton's stratified moving-medium ray equations via RK4 (with numerical verification of Snell's invariant) under an elevated thermal inversion and low-level jet, coupling geometric ray-tube caustic focusing with the **Kinney–Graham (1985)** peak overpressure model.

---

## Repository Structure

```text
flight-safety-3dof-simulator/
├── run_flight_safety_iip_fts.m     # Nominal vs. TVC hardover fault with/without AFTS containment
├── run_monte_carlo_dispersion.m    # Paired N=200 Monte Carlo analysis & 3-sigma impact ellipses
├── run_acoustic_blast_safety.m     # 2D Hamilton ray tracing + Kinney-Graham caustic overpressure
├── test_3dof_single.m              # Unit verification: wind vs. zero-wind trajectory & Max-Q
├── models/
│   ├── propagate_3dof_enu.m        # RK4 3-DoF propagator with online IIP & AFTS trigger logic
│   ├── rocket_ode_3dof.m           # Variable-mass EOM, fault injection & breakup drag multiplier
│   ├── compute_iip_3dof.m          # Vacuum analytical & 3-DoF atmospheric IIP predictor
│   ├── isa_atmosphere.m            # Simplified ISA density, temperature & speed of sound
│   ├── drag_coeff_mach.m           # Transonic/supersonic Cd(M) lookup curve
│   ├── wind_profile_enu.m          # Surface wind + Gaussian tropopause jet stream
│   ├── ray_trace_2d.m              # 2D stratified moving-atmosphere RK4 acoustic ray tracer
│   └── blast_overpressure_kg.m     # Kinney-Graham (1985) peak side-on blast overpressure
├── utils/
│   └── gauss_markov_fn.m           # First-order Gauss-Markov stochastic gust generator
└── results/
    ├── flight_safety_iip_fts_corridor.png
    ├── flight_safety_monte_carlo_footprint.png
    └── flight_safety_acoustic_blast.png
```

---

## Visual Results

### 1. Real-Time IIP Monitoring & Autonomous FTS Containment (`run_flight_safety_iip_fts.m`)

Compares three ascent scenarios from a generic coastal launch range (offshore azimuth $350^\circ$, cross-range Flight Safety Limit `FSL` at $+5.5\text{ km}$, and protected coastal `No-Go` boundary at $+8.5\text{ km}$):
* **Nominal Ascent (AFTS Armed):** Confirms zero false terminations—the 3-DoF atmospheric IIP reaches $\sim +4.6\text{ km}$ at $t = 90\text{ s}$, maintaining nearly $1\text{ km}$ of margin below the `FSL`, while illustrating the divergence between analytical vacuum IIP and atmospheric drag-corrected IIP.
* **TVC Hardover ($+12^\circ$ Eastward at $t = 22\text{ s}$) — No FTS:** The vehicle veers sharply inland and breaches the protected coastline, impacting around $+23.3\text{ km}$ cross-range.
* **TVC Hardover — AFTS Active:** The real-time IIP monitor detects the `FSL` crossing at $t = 37.0\text{ s}$, applies a $0.5\text{ s}$ detection/actuation latency (thrust cutoff at $37.5\text{ s}$), and contains the impact near $+5.9\text{ km}$—preserving a $\sim 2.6\text{ km}$ buffer before the `No-Go` line.

![Real-Time IIP Monitoring and Autonomous FTS Corridor Containment](results/flight_safety_iip_fts_corridor.png)

---

### 2. Monte Carlo Impact Dispersion & $3\sigma$ Footprints (`run_monte_carlo_dispersion.m`)

Runs $N = 200$ paired ascent-abort simulations ($t_{\text{abort}} = 50\text{ s}$) perturbing mean wind intensity ($\pm 20\%$, $3\sigma$), stochastic Gauss-Markov gusts, $C_D$ ($\pm 10\%$), thrust ($\pm 2\%$), $I_{sp}$ ($\pm 1\%$), launch pointing ($\pm 0.5^\circ$), and FTS cutoff jitter ($\pm 0.3\text{ s}$):
* **Intact Thrust Termination ($1.0\times C_D$) vs. Fragmented FTS Debris ($4.5\times C_D$):** Lowering the ballistic coefficient via breakup causes strong aerodynamic braking (shortening the North downrange centroid by $\sim 2\text{ km}$) and extends descent duration, allowing crosswinds to push the debris centroid $\sim +0.5\text{ km}$ Eastward (*downwind drift*).
* **Statistical Containment:** Both impact ensembles align closely with their exact $\chi^2_2$ 95% and 99.73% ($3\sigma$) covariance ellipses and remain completely clear of the Eastern coastal `No-Go` boundary ($E \ge 4.0\text{ km}$). The right panel visualizes 25 paired 3D descent plumes above the ground footprints.

![Monte Carlo 3-DoF Impact Dispersion and 3-Sigma Ellipses](results/flight_safety_monte_carlo_footprint.png)

---

### 3. Atmospheric Acoustic Ray Tracing & Blast Overpressure (`run_acoustic_blast_safety.m`)

Evaluates far-field acoustic refraction and blast wave hazard for a catastrophic pad/low-altitude propellant event ($30\,000\text{ kg}$ propellant, $15\%$ TNT equivalency $\rightarrow W_{\text{TNT}} = 4\,500\text{ kg}$, $1.8\times$ hemispherical ground reflection) under an elevated boundary-layer thermal inversion and low-level jet (LLJ):
* **Stratified Wind & Thermal Refraction (Left & Top-Right):** Against the wind ($c_{\text{eff}} = c - w$), rays refract upward and create an upwind **acoustic shadow zone**. Downwind ($c_{\text{eff}} = c + w$), the elevated speed maximum forms an acoustic duct that traps rays below the critical angle $\theta_{\text{crit}}$ and refracts them back to the ground, converging at a caustic edge at $11.5\text{ km}$.
* **Caustic Overpressure Amplification (Bottom-Right):** Couples geometric ray-tube focusing (with an Airy/diffraction cap) to the **Kinney–Graham (1985)** overpressure curve. While homogeneous spreading predicts $\sim 0.15\text{ kPa}$ at $11.5\text{ km}$, downwind caustic focusing amplifies peak overpressure to **$0.51\text{ kPa}$**, exceeding the $0.35\text{ kPa}$ distant-focusing alert threshold and illustrating why meteorological Go/No-Go checks are critical for Flight Safety.

![2D Acoustic Ray Tracing and Blast Overpressure Focusing](results/flight_safety_acoustic_blast.png)

---

## How to Run

Open MATLAB in the repository root and run any of the analysis scripts (local `models/` and `utils/` paths are added automatically):

```matlab
run('run_flight_safety_iip_fts.m');
run('run_monte_carlo_dispersion.m');
run('run_acoustic_blast_safety.m');
run('test_3dof_single.m');
```