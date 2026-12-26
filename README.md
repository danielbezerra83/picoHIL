# picoHIL

**Embedded electrical circuit simulation with Hardware-in-the-Loop (HIL) interaction**

[![License: GPL-3.0](https://img.shields.io/badge/license-GPL--3.0-blue.svg)](LICENSE)
![Language: C](https://img.shields.io/badge/language-C-informational)
![Tested platform](https://img.shields.io/badge/tested-Raspberry%20Pi%20Pico%202-success)

**Languages:** **English** | [Português (Brasil)](README.pt-BR.md)

**picoHIL** is an experimental project that runs electrical circuit models on a microcontroller and lets them interact with physical signals. Its core, **picoSPICE**, uses nodal analysis and linear-system solvers to compute electrical quantities. ADC inputs acquire external excitations, while filtered PWM outputs make computed voltages or currents observable.

The goal is to explore an accessible platform for **teaching, experimentation, and research in embedded simulation and Hardware-in-the-Loop**. Execution is described as **near-real-time**: performance depends on the number of circuit nodes and elements. This documentation does not claim deterministic timing guarantees.

> **Project status:** experimental. The tests described in the original project documentation were performed on the **Raspberry Pi Pico 2**. Compatibility with other boards should not be assumed.

## Contents

1. [Overview and architecture](#overview-and-architecture)
2. [Features](#features)
3. [Hardware and connections](#hardware-and-connections)
4. [Getting started](#getting-started)
5. [picoSPICE simulation engine](#picospice-simulation-engine)
6. [Experimental examples](#experimental-examples)
7. [Performance and limitations](#performance-and-limitations)
8. [Repository structure](#repository-structure)
9. [Roadmap](#roadmap)
10. [Contributing, license, and contact](#contributing-license-and-contact)

## Overview and architecture

The idea is to run a *virtual* circuit inside the microcontroller while providing physical interfaces for injecting signals and observing results.

**Figure 1 — Conceptual picoHIL architecture**

```mermaid
flowchart LR
    EXT[External sources and signals] --> ADC[ADC inputs]
    GPIO[Digital inputs] --> SW[Switch control]
    ADC --> SIM
    SW --> SIM
    subgraph MCU[Microcontroller — Raspberry Pi Pico 2]
      SIM[picoSPICE<br/>Nodal analysis and solvers]
      SIM --> PWM[PWM outputs]
    end
    PWM --> RC[RC filters and buffers]
    RC --> OBS[Oscilloscope / external system]
```

*Conceptual diagram, not an electrical schematic or an exact representation of the firmware implementation.*

The general workflow involves reading inputs, updating the simulated circuit's excitations, solving the equation system, and exposing computed quantities through the outputs. Scheduling and timing details should be checked in the source code.

## Features

- **Linear solvers:** solution of systems of the form `A·x = b`.
- **picoSPICE:** compact nodal-analysis circuit engine.
- **External excitations:** ADC acquisition, with range and offset conditioning where required.
- **Observation of simulated quantities:** PWM outputs combined with RC filters as approximate digital-to-analog converters (*PWM-DACs*).
- **Digital control:** I/O inputs for controlling `SWITCH` elements.
- **Near-real-time execution:** dependent on circuit complexity.
- **Dual-core exploration:** the original project mentions an initial dual-core implementation in version 0.3; its current status should be verified in the firmware.

## Hardware and connections

### Platform

The **Raspberry Pi Pico 2** is the platform explicitly reported as tested in the original documentation. Hardware design files are available under [`HDK/Sch+PCB`](HDK/Sch%2BPCB), and source code under [`firmware`](firmware).

### Signal mapping

| Function | GPIO | Channel / output |
|---|---|---|
| Analog input | GP26 | ADC0 |
| Analog input | GP27 | ADC1 |
| Analog input | GP28 | ADC2 |
| PWM output | GP16 | PWM0A |
| PWM output | GP17 | PWM0B |
| PWM output | GP18 | PWM1A |
| PWM output | GP19 | PWM1B |

Digital inputs for switch control are envisaged, but their pin assignments are not specified in this overview. Check the firmware and schematic before wiring the hardware.

### PWM output conditioning

The project describes **four RC filters**, each using **R = 2.2 kΩ** and **C = 10 nF**, plus an **LM358 voltage follower** on each channel.

**Figure 2 — PWM-DAC output principle**

```mermaid
flowchart LR
    P[PWM GPIO] --> R[Resistor<br/>2.2 kΩ]
    R --> N[Filtered node]
    N --> B[LM358 buffer]
    B --> O[Approximate analog output]
    N --- C[Capacitor<br/>10 nF to GND]
```

*Simplified functional diagram: refer to the schematic for power supplies, connections, and actual electrical details.*

For an ideal first-order RC filter, the nominal cutoff frequency is:

$$
f_c = \frac{1}{2\pi RC} \approx 7.23\ \text{kHz}.
$$

This value is **not** the simulation update rate and does not guarantee any particular conversion resolution or quality. Ripple, usable bandwidth, output range, and dynamic response depend on PWM frequency, loading, and analog circuitry.

> **Caution:** do not connect external voltages directly to ADC inputs without checking the board's electrical limits and the required conditioning. The LM358 also requires consideration of supply voltages, input common-mode range, and output swing. Consult the official component documentation and schematics before powering the circuit.

## Getting started

### Requirements

- **Raspberry Pi Pico 2** board and suitable USB cable.
- Computer with **Visual Studio Code**.
- **Raspberry Pi Pico extension** for VS Code and its required build tools.
- Interface hardware if you intend to connect external signals to ADC inputs and PWM-DAC outputs.

### Get the project

Clone the repository or download the source through GitHub:

```bash
git clone https://github.com/danielbezerra83/picoHIL.git
cd picoHIL
```

### Build and flash

1. Install VS Code and the Raspberry Pi Pico extension.
2. Open or import the firmware project under [`firmware/`](firmware/).
3. Select **Raspberry Pi Pico 2** as the target, using the settings supported by the project and extension.
4. Build the firmware.
5. Flash the resulting binary using your environment's supported procedure.
6. Run an example and inspect the signals using suitable instrumentation.

> **Reproducibility note:** the original README does not pin SDK, compiler, or extension versions or provide universal build commands. These are general steps, not a procedure validated on every machine. Inspect the configuration and instructions in `firmware/` before building.

## picoSPICE simulation engine

picoSPICE is described as a compact **nodal-analysis** engine based on linear-system solvers:

$$
A\,\mathbf{x}=\mathbf{b}
$$

In this general representation:

- **A** contains the system coefficients;
- **x** is the vector of unknown quantities;
- **b** contains contributions from sources and other known terms.

The exact unknowns, handling of dynamic elements, and numerical methods should be checked in the source code. **This document does not assume a particular integration algorithm or a complete SPICE element library.**

### Elements and capabilities mentioned

| Capability | Evidence in the original documentation |
|---|---|
| Linear-system solvers | Explicitly described |
| Nodal analysis | Explicitly described |
| Internal sources and ADC excitations | Shown in examples |
| RL and RLC circuits | Shown in examples |
| Controlled `SWITCH` elements | Mentioned as an I/O application |

A future reference guide could list implemented components, their equations, parameters, and limitations directly from the firmware.

## Experimental examples

The following experiments are described in the original README. Quantitative reproduction still requires complete component values, firmware settings, and measurement conditions.

### Example 1 — RL circuit with two series voltage sources

An RL circuit is excited by a combination of:

- an **internal 60 Hz sinusoidal source**;
- an **external source acquired through an ADC**.

PWM-DAC outputs allow observation of quantities computed by the simulated circuit.

**Figure 3 — Conceptual RL experiment**

```mermaid
flowchart LR
    S1[Internal sinusoidal source<br/>60 Hz] --> SUM[Series connection]
    S2[External source<br/>ADC] --> SUM
    SUM --> RL[RL model in picoSPICE]
    RL --> V[Computed voltage]
    RL --> I[Inductor current]
    V --> DAC1[PWM-DAC]
    I --> DAC2[PWM-DAC]
```

**Experimental result:** [RL circuit simulation capture](images/RLSINEXTv0.png).

In the oscilloscope capture described in the original documentation:

- **Channel 4 (blue):** external voltage;
- **Channel 1 (yellow):** combined source voltage;
- **Channel 2 (light blue):** emulated inductor current represented by an output signal.

> Quantitative interpretation of current requires knowing the scaling between the simulated quantity and the output voltage.

### Example 2 — RLC circuit with external excitation

The second experiment uses an external sinusoidal source acquired through an ADC to excite a simulated RLC circuit. The original documentation presents operation **near resonance** and **above the resonant frequency**.

**Figure 4 — Conceptual RLC experiment**

```mermaid
flowchart LR
    ADC[External sinusoidal source<br/>ADC] --> RLC[RLC model in picoSPICE]
    RLC --> IL[Inductor current]
    RLC --> VC[Capacitor voltage]
    IL --> P1[PWM-DAC]
    VC --> P2[PWM-DAC]
```

**Experimental results:**

- [RLC response near resonance](images/RLCEXTfRESv0.png).
- [RLC response above resonance](images/RLCEXT_AbvfRESv0.png).

The measurement description identifies:

- **Channel 4 (blue):** external excitation voltage;
- **Channel 1 (yellow):** emulated inductor current;
- **Channel 2 (light blue):** emulated capacitor voltage.

**Suggested improvement:** publish the circuit schematic, R/L/C values, source amplitude and frequency, integration step, channel scales, and a comparison against an analytical solution or reference simulator.

## Performance and limitations

Performance depends on circuit topology and size, as well as execution settings. The original README **does not provide complete quantitative characterization**, so no simulation rates, latencies, numerical errors, or maximum node counts are claimed here.

Recommended future measurements:

| Metric | Suggested reporting |
|---|---|
| Time per iteration | Mean, maximum, and variability across circuits |
| Circuit complexity | Number of nodes and elements |
| Simulation step | Configured value and selection criterion |
| Numerical error | Comparison with an analytical reference or validated simulator |
| Input/output latency | Time from acquisition through computation to PWM update |
| PWM-DAC quality | Ripple, frequency response, and settling |

**Near-real-time does not automatically imply deterministic real-time behavior.** Deadline compliance must be demonstrated through measurements for each configuration and use case.

## Repository structure

| Path | Purpose |
|---|---|
| [`firmware/`](firmware/) | Embedded source code |
| [`HDK/Sch+PCB/`](HDK/Sch%2BPCB/) | Schematic and PCB materials |
| [`images/`](images/) | Project images and experimental captures |
| [`LICENSE`](LICENSE) | License terms |
| [`README.md`](README.md) | English project overview |
| [`README.pt-BR.md`](README.pt-BR.md) | Brazilian Portuguese documentation |

## Roadmap

The following items combine goals stated in the original project with proposed documentation and validation work. **Unchecked items are not claimed as completed features.**

### Goals mentioned in the project

- [ ] Fix known bugs.
- [ ] Explore support for other platforms, including STM32, first-generation Raspberry Pi Pico, and TMS320F28xxx.
- [ ] Expand examples and circuit types.
- [ ] Improve dual-core execution, separating simulation and communication where applicable.
- [ ] Investigate an I²C display as a small oscilloscope on dual-core platforms.

### Suggested documentation and quality improvements

- [ ] Publish a verified list of supported components.
- [ ] Document numerical solution and integration methods.
- [ ] Add full parameters and schematics for examples.
- [ ] Benchmark performance and accuracy against reference cases.
- [ ] Record tool versions and reproducible build instructions.
- [ ] Add automated tests and contributor guidance.

## Contributing, license, and contact

Contributions are welcome through *issues* and *pull requests* on [GitHub](https://github.com/danielbezerra83/picoHIL). When reporting a problem, include the board, code revision, circuit tested, expected behavior, and observed behavior.

The project is distributed under **GPL-3.0**. See [`LICENSE`](LICENSE) for the complete terms.

**Contact listed in the project:** daniel.bez.ifce@gmail.com

---

**Happy simulating!**
