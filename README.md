# Closed-Loop Adaptive 3-Waveform Signal Generator (STM32 MBD)

Model-Based Design (MBD) and MATLAB/Simulink simulation of a continuous-phase three-waveform signal generator (**Sine**, **Square**, and **Triangle**) featuring dual discrete-time closed-loop adaptive controllers (MIT rule) modeled after **STM32** hardware constraints.

> **Scope:** Pure Simulink simulation modeling realistic embedded microcontroller constraints (`1 kHz` timer ISR, `12-bit` ADC/DAC quantization, saturation, and integrator anti-windup).

---

## System Architecture

![Top-Level Simulink Model](figures/top_level.png)

The closed-loop architecture consists of four modular stages:
1. **Continuous-Phase Waveform Core (`Wave_Generator`)** – Synthesizes phase-continuous Sine, Square, and Triangle waves simultaneously from an integrated phase accumulator.
2. **Parametric Disturbance Plant** – Injects a `-20%` frequency gain drop at `t = 2 s` (oscillator drift) and a `-40%` amplitude gain drop at `t = 4 s` (load variation).
3. **Waveform-Invariant Estimators** – Extracts peak amplitude via full-wave rectification + waveform scaling + 2nd-order Butterworth LPF, and frequency via rising zero-crossing detection.
4. **STM32 Digital Adaptive Controller (`STM32_Controller`)** – Independent discrete-time MIT adaptive channels for amplitude and frequency regulation.

---

## Mathematical Formulation

### 1. Continuous-Phase Waveform Synthesis
To prevent phase discontinuities during online frequency adaptation, the instantaneous phase is accumulated by integration:

$$\theta(t) = \int_0^t 2\pi\, f_{\mathrm{act}}(\tau)\,d\tau$$

$$y_{\sin}(t) = A(t)\sin(\theta(t)), \qquad y_{\mathrm{sq}}(t) = A(t)\operatorname{sgn}(\sin(\theta(t))), \qquad y_{\mathrm{tri}}(t) = \frac{2}{\pi}A(t)\arcsin(\sin(\theta(t)))$$

![Wave Generator Subsystem](figures/wave_generator.png)

### 2. Feedback Estimators
* **Amplitude Estimation:** Full-wave rectified signal scaled by $\alpha_w \in \{\pi/2\;\text{(Sine)},\; 1\;\text{(Square)},\; 2\;\text{(Triangle)}\}$ and filtered by a 2nd-order Butterworth LPF ($f_c \approx 1.125\,\text{Hz}$, $\zeta = 0.707$):

$$H_{\mathrm{LPF}}(s) = \frac{1}{0.02s^2 + 0.2s + 1}$$

* **Frequency Estimation:** Rising zero-crossing period measurement $T_k = t_k - t_{k-1}$ with division-by-zero protection (`[0.005, 10] s`) and initial `Unit Delay = -0.2` for bumpless startup at `5 Hz`:

![Frequency Estimator Subsystem](figures/freq_estimator.png)

### 3. Discrete-Time MIT Adaptive Law (STM32 Model)
Each channel runs at $T_s = 0.001\,\text{s}$ (`1 kHz`) using Forward Euler integration and `12-bit` quantization (`10/4096 V`):

$$u[k] = \hat{\theta}[k]\,r[k], \qquad e[k] = r[k] - \hat{y}_q[k]$$

$$\hat{\theta}[k+1] = \operatorname{sat}_{[0.1,\,5]}\!\Big(\hat{\theta}[k] + T_s\,\gamma\,e[k]\,r[k]\Big), \qquad \gamma = 0.06$$

Under the `-20%` frequency disturbance ($k_f = 0.8$) and `-40%` amplitude disturbance ($k_A = 0.6$), the adaptive gains converge to their exact theoretical targets:

$$\hat{\theta}_f^* = \frac{1}{0.8} = 1.250, \qquad \hat{\theta}_A^* = \frac{1}{0.6} \approx 1.667$$

![STM32 Adaptive Controller Subsystem](figures/stm32_controller.png)

---

## Key Simulation Parameters

| Component | Parameter | Value |
| :--- | :--- | :--- |
| **Solver** | Type / Max Step / Stop Time | `ode45` / `1e-4 s` / `10 s` |
| **Reference Setpoints** | Amplitude / Frequency | `5 V` / `5 Hz` |
| **Disturbances** | Frequency Drop (`t = 2 s`) / Amplitude Drop (`t = 4 s`) | `-20%` (`k_f = 0.8`) / `-40%` (`k_A = 0.6`) |
| **STM32 Controller** | Sampling Time ($T_s$) / Adaptation Gain ($\gamma$) | `0.001 s` (`1 kHz`) / `0.06` |
| **Quantization & Limits** | ADC & DAC Resolution / Output Saturation | `12-bit` (`10/4096`) / `[0.1, 15]` |

---

## Simulation Results

All three waveforms demonstrate clean disturbance rejection, complete loop decoupling, and zero-overshoot parameter convergence ($\hat{\theta}_f \to 1.250$, $\hat{\theta}_A \to 1.667$).

### Sine Wave (`Wave_Select = 1`)
![Sine Wave Results](figures/sine_results.png)

### Square Wave (`Wave_Select = 2`) — Zero Amplitude Ripple
![Square Wave Results](figures/square_results.png)

### Triangle Wave (`Wave_Select = 3`)
![Triangle Wave Results](figures/triangle_results.png)

| Metric | Sine (`1`) | Square (`2`) | Triangle (`3`) |
| :--- | :---: | :---: | :---: |
| Rectifier Scale Factor ($\alpha_w$) | $\pi/2$ | `1` | `2` |
| Steady-State Amplitude Ripple | `~1.69%` | `0.00%` | `~2.05%` |
| Converged Frequency Gain ($\hat{\theta}_f$) | `1.250` | `1.250` | `1.250` |
| Converged Amplitude Gain ($\hat{\theta}_A$) | `1.667` | `1.667` | `1.667` |
| Steady-State Error (`t = 10 s`) | `< 0.1%` | `< 0.05%` | `< 0.1%` |

---

## How to Run
1. Clone this repository and open MATLAB.
2. Open `model/Adaptive_3Wave_SignalGen_STM32.slx` in Simulink.
3. Double-click the `wave select` constant block and set it to `1` (Sine), `2` (Square), or `3` (Triangle).
4. Click **Run** (`Stop Time = 10 s`, `Max step size = 1e-4 s`) and inspect the four scopes (`Scope`, `Scope amp`, `Scope_Freq`, `Scope1`).

## License
Released under the [MIT License](LICENSE).
