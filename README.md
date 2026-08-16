# Context-Adaptive Sensor Trust Agent

<p align="center">
  <a href="#quick-start"><img src="https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white" alt="Python 3.9+"></a>
  <a href="#physical-webots-demonstration"><img src="https://img.shields.io/badge/Webots-R2025a-263238" alt="Webots R2025a"></a>
  <a href="#verification"><img src="https://img.shields.io/badge/tests-23%2F23%20passing-2ea44f" alt="23/23 tests passing"></a>
  <a href="#computational-profile"><img src="https://img.shields.io/badge/core%20runtime-stdlib%20only-2ea44f" alt="Standard-library core"></a>
  <a href="https://github.com/AnnyaB/context-adaptive-sensor-trust-agent/tree/v1.0.0-lec-ai"><img src="https://img.shields.io/badge/release-v1.0.0--lec--ai-0969da" alt="v1.0.0-lec-ai"></a>
  <a href="#video-demonstration"><img src="https://img.shields.io/badge/demo-3%20Webots%20scenes-d73a49" alt="Three-scene Webots demo"></a>
  <a href="#citation"><img src="https://img.shields.io/badge/citation-CFF-8a2be2" alt="Citation CFF"></a>
</p>

<p align="center">
  <a href="#overview">Overview</a> ·
  <a href="#task">Task</a> ·
  <a href="#method">Method</a> ·
  <a href="#results">Results</a> ·
  <a href="#video-demonstration">Video Demo</a> ·
  <a href="#physical-webots-demonstration">Webots Demo</a> ·
  <a href="#inspectable-decision-trace">Decision Trace</a> ·
  <a href="#quick-start">Quick Start</a> ·
  <a href="#verification">Verification</a> ·
  <a href="#research-context">Research Context</a> ·
  <a href="#citation">Citation</a>
</p>

A compact embodied decision agent for **reconciling conflicting force and vision sensor readings before a household robot commits to a lift**. I model source reliability as a function of the observed context, recent verified history, confidence, and stream stability, then execute the resulting **LIFT / NO_LIFT** decision in a physics-based Webots apartment.

The project addresses one question:

> **When two sensors contradict each other, which source should the robot trust in this context, and why?**

## Video Demonstration

<p align="center">
  <strong>Complete three-scenario physical execution in Webots</strong>
</p>

<div align="center">
  <video src="https://github.com/user-attachments/assets/9dfa811e-af4f-455f-9829-219deddf9bd6" width="820" controls poster="./assets/scenario_1_force_lift.png"></video>
</div>

<p align="center">
  <sub>
    <b>Scenario 1 — Force → LIFT</b>
    &nbsp; · &nbsp;
    <b>Scenario 2 — Vision → NO_LIFT</b>
    &nbsp; · &nbsp;
    <b>Scenario 3 — Near tie → ABSTAIN / NO_LIFT</b>
  </sub>
</p>

<p align="center">
  <a href="https://github.com/user-attachments/assets/9dfa811e-af4f-455f-9829-219deddf9bd6"><strong>Open the demonstration directly ↗</strong></a>
</p>

The demonstration executes the complete arbitration spectrum sequentially. In Scenario 1, contextual evidence favors force and the robot completes a verified physical pick-and-place. In Scenario 2, reliability shifts to vision and the robot executes a collision-free `NO_LIFT`. In Scenario 3, the trust margin is too small to justify either source, so the agent abstains and preserves physical clearance.

<table>
<tr>
<td width="33%"><img src="./assets/scenario_1_force_lift.png" alt="Scenario 1 force wins and lifts the transparent storage box"></td>
<td width="33%"><img src="./assets/scenario_2_vision_no_lift.png" alt="Scenario 2 vision wins and refuses the ceramic jar"></td>
<td width="33%"><img src="./assets/scenario_3_abstain_no_lift.png" alt="Scenario 3 near tie causes abstention for the apple"></td>
</tr>
<tr>
<td><b>1. Force wins → LIFT</b><br>Transparent box is physically transferred into the green bin.</td>
<td><b>2. Vision wins → NO_LIFT</b><br>Ceramic jar remains untouched under a collision-free refusal.</td>
<td><b>3. Near tie → ABSTAIN</b><br>Apple remains untouched when source trust is unresolved.</td>
</tr>
</table>

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Overview

The agent executes an explicit multi-step control loop:

```text
OBSERVE CONTEXT
      ↓
QUERY FORCE ──→ ASSESS FORCE
      ↓
QUERY VISION ─→ ASSESS VISION
      ↓
DETECT DISAGREEMENT
      ↓
CONTEXT-CONDITIONED TRUST
      ↓
SELECT FORCE / VISION / ABSTAIN
      ↓
ACTION TRUST GATE
      ↓
LIFT / NO_LIFT
      ↓
WRITTEN JUSTIFICATION
      ↓
PHYSICAL EXECUTION
```

The same decision kernel drives the CLI trace, structured outputs, tests, and Webots controller, keeping arbitration behavior consistent across interfaces.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Task

A household robot receives two independent estimates of whether an object is safe to lift. The estimates can conflict because each sensor fails under different conditions:

- vision quality changes with **lighting** and **material appearance**;
- force estimates degrade under **sensor noise** and unstable recent behavior;
- recent verified outcomes provide evidence about which modality has been reliable in similar contexts.

I resolve the conflict explicitly rather than collapsing the two streams into a single average. Every decision records:

- both sensor predictions;
- confidence and stream noise;
- context-conditioned recent reliability;
- final trust scores;
- selected source or abstention;
- trust margin and action gate;
- written justification.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Method

For sensor \(i\), the agent computes:

```text
p_safe_i     = mean(stream_i)
confidence_i = 2 * |p_safe_i - 0.5|
noise_i      = population_std(stream_i)
stability_i  = exp(-4 * noise_i)
history_i    = context-weighted Beta posterior mean of verified correctness
trust_i      = history_i * (0.5 + 0.5 * confidence_i) * stability_i
```

### Context-conditioned reliability

Verified historical observations are weighted by:

- **material similarity** — same-material evidence receives the highest weight;
- **lighting similarity** — reliability evidence decays with lighting mismatch;
- **recency** — older evidence contributes less than recent evidence.

A Beta(1, 1) prior regularizes sparse history toward neutral reliability. Historical labels are separated from the current decision; current ground truth is excluded from arbitration.

### Arbitration and action gate

For conflicting predictions:

1. compute trust for force and vision;
2. select the higher-trust source when the margin is at least `0.08`;
3. abstain when the trust margin is smaller;
4. permit `LIFT` only when the selected source predicts SAFE and selected trust is at least `0.55`.

This separates **epistemic arbitration** from **physical action gating**.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Results

| Scenario | Context | Force trust | Vision trust | Resolution | Robot action | Physical result |
|---|---|---:|---:|---|---|---|
| **1 — transparent storage box** | dim light, stable force evidence | **0.674** | 0.121 | **force wins** | **LIFT** | grasp maintained through transfer; `placed_in_bin=True` |
| **2 — opaque ceramic jar** | bright light, noisy force stream | 0.134 | **0.680** | **vision wins** | **NO_LIFT** | clearance preserved; `contact_detected=False` |
| **3 — apple near-tie** | nearly equal contextual reliability | 0.444 | 0.441 | **abstain** | **NO_LIFT** | clearance preserved; `contact_detected=False` |

The first two scenarios use conflicting SAFE/UNSAFE sensor predictions but choose **different winning sources and different robot actions**. The third scenario exercises the uncertainty boundary: a `0.003` trust margin triggers abstention rather than an arbitrary source preference.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Physical Webots Demonstration

I execute the decisions inside Cyberbotics Webots R2025a using the official `complete_apartment.wbt` household environment. The task station contains a four-DOF manipulator, analytical Cartesian inverse kinematics, joint-position feedback, a physical `VacuumGripper`, three household objects, and a collision-enabled destination bin.

### Scenario 1 — force wins → LIFT

<p align="center">
  <img src="./assets/scenario_1_force_lift.png" width="82%" alt="Scenario 1 force wins and the storage box is transferred into the green bin">
</p>

The transparent storage box is evaluated under dim lighting. Force predicts SAFE while vision predicts UNSAFE. Context-matched history and stream stability give force the higher trust score (`0.674` vs `0.121`). The robot commits to **LIFT**, acquires the object with the physical vacuum gripper, verifies grasp presence through every transfer waypoint, lowers the object into the green bin, releases it, and verifies the final position with `placed_in_bin=True`.

### Scenario 2 — vision wins → NO_LIFT

<p align="center">
  <img src="./assets/scenario_2_vision_no_lift.png" width="82%" alt="Scenario 2 vision wins and the ceramic jar remains untouched">
</p>

The opaque ceramic jar is evaluated under bright lighting with a noisy force stream. Vision receives the stronger contextual reliability score (`0.680` vs `0.134`) and predicts UNSAFE. The robot executes a **NO_LIFT** inspection pose with the gripper off. The controller verifies `no_lift_clearance_ok=True`, `contact_detected=False`, and `grasp_presence=False`; the jar remains on the table.

### Scenario 3 — near tie → ABSTAIN / NO_LIFT

<p align="center">
  <img src="./assets/scenario_3_abstain_no_lift.png" width="82%" alt="Scenario 3 near-tie arbitration causes abstention and leaves the apple untouched">
</p>

The apple produces a near-tie between force and vision (`0.444` vs `0.441`). The `0.003` margin is below the discrimination threshold, so the agent **abstains**. The physical controller keeps the gripper off, maintains inspection clearance, verifies zero contact, and returns **NO_LIFT**.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Inspectable Decision Trace

Run any scenario with the full reasoning trace:

```bash
python3 agent.py --scenario 1 --trace
python3 agent.py --scenario 2 --trace
python3 agent.py --scenario 3 --trace
```

Example structure:

```text
OBSERVE context material=... lighting=...
QUERY force sensor
FORCE p_safe=... confidence=... noise=... stability=... context_history=... trust=...
QUERY vision sensor
VISION p_safe=... confidence=... noise=... stability=... context_history=... trust=...
DETECT disagreement=true
ARBITRATE selected_source=... margin=...
GATE ... action=...
ACT ...
JUSTIFY ...
```

## Quick Start

Python 3.9+ is sufficient for the core agent. The decision path uses the Python standard library only.

```bash
python3 -m unittest -v
python3 agent.py --scenario 1 --trace
python3 agent.py --scenario 2 --trace
python3 agent.py --scenario 3 --trace
python3 agent.py --json > decisions.json
python3 agent.py --html report.html
```

`--json` emits machine-readable decision records. `--html` produces a self-contained local report.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Reproducibility

The core decision path is deterministic. A clean checkout requires **Python 3.9+** and no third-party Python packages.

```bash
git clone https://github.com/AnnyaB/context-adaptive-sensor-trust-agent.git
cd context-adaptive-sensor-trust-agent

python3 -m unittest -v
python3 agent.py --scenario 1 --trace
python3 agent.py --scenario 2 --trace
python3 agent.py --scenario 3 --trace
```

A correct replay produces the following arbitration outcomes:

| Scenario | Conflict resolution | Action |
|---|---|---|
| **1 — transparent box, dim lighting** | `force` selected | `LIFT` |
| **2 — opaque jar, bright lighting / noisy force** | `vision` selected | `NO_LIFT` |
| **3 — near tie** | `none` / abstain | `NO_LIFT` |

The force and vision values in `scenarios.json` are **deterministic independent replay inputs** used to exercise the arbitration policy. They are not generated by the Webots camera or gripper. The `query_sensor()` boundary is intentionally isolated so hardware, ROS, RPC, or learned-estimator adapters can replace the replay sources without changing the arbitration logic.

Physical simulation replay requires **Cyberbotics Webots R2025a on macOS**. The launcher checks `~/Applications/Webots.app` and `/Applications/Webots.app`; the exact physical replay command is documented in [Webots Execution](#webots-execution) below.

Generated `report.html`, `decisions.json`, the derived Webots world, Python caches, and Webots cache files are intentionally excluded from version control.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Webots Execution

The macOS launcher uses the full Cyberbotics R2025a application bundle and derives the task world from the installed official complete-apartment sample.

### One-command three-scenario replay

```bash
bash webots/run_demo_macos.sh 1,2,3
```

This executes the complete decision spectrum sequentially: **force-selected LIFT**, **vision-selected NO_LIFT**, and **near-tie abstention**.

Run individual scenarios when inspecting one branch in isolation:

```bash
bash webots/run_demo_macos.sh 1   # force wins -> physical pick-and-place
bash webots/run_demo_macos.sh 2   # vision wins -> collision-free NO_LIFT
bash webots/run_demo_macos.sh 3   # near tie -> abstain -> collision-free NO_LIFT
bash webots/run_demo_macos.sh     # replay all scenarios
```

Scenario 1 reports a successful physical chain only after the grasp survives every transfer stage and the object is verified inside the destination bin:

```text
grasp_presence=True action=LIFT
grasp_check phase='vertical lift' present=True
grasp_check phase='transfer 1/3' present=True
grasp_check phase='transfer 2/3' present=True
grasp_check phase='transfer 3/3' present=True
grasp_check phase='lower into bin' present=True
placed_in_bin=True target_position=(...)
```

The refusal branches verify physical clearance:

```text
no_lift_clearance_ok=True contact_detected=False
grasp_presence=False action=NO_LIFT
```

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Verification

```bash
python3 -m unittest -v
```

The repository contains **23 semantic and integration tests** covering:

- different source winners and actions in the required conflict cases;
- source-name symmetry;
- context-only counterfactual winner flips;
- noise monotonicity;
- near-tie abstention;
- SAFE agreement through the action gate;
- invalid and non-finite sensor inputs;
- valid HTML generation;
- shared `agent.py` reuse inside Webots;
- analytical IK / forward-kinematics round trips;
- measured `PositionSensor` convergence;
- physical countertop and bin collision geometry;
- grasp-required lift execution;
- grasp continuity during transfer;
- collision-free NO_LIFT inspection;
- final bin-placement verification.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Computational Profile

```text
time:                O(force_samples + vision_samples + force_history + vision_history)
memory:              O(n) transient sensor/history storage
network calls:       0
model inference:     0
third-party Python:  0 runtime packages
```

The explicit arithmetic keeps the decision path fast, reproducible, and fully inspectable.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Repository Structure

```text
agent.py                                           context-adaptive arbitration kernel
scenarios.json                                     force/vision streams + contextual evidence
test_agent.py                                      23 semantic and integration tests
manipulator_kinematics.py                          analytical IK/FK for physical execution
view_math.py                                       Webots recording-view geometry
CITATION.cff                                       machine-readable software citation
COPYRIGHT.md                                       authorship and rights notice
THIRD_PARTY_NOTICES.md                             Webots attribution and license boundaries
assets/
  scenario_1_force_lift.png                        force wins -> physical lift result
  scenario_2_vision_no_lift.png                    vision wins -> no-contact refusal
  scenario_3_abstain_no_lift.png                   near tie -> abstention
webots/
  build_complete_apartment.py                      derives the household task world
  run_demo_macos.sh                                macOS Webots launcher
  controllers/sensor_trust_demo/
    sensor_trust_demo.py                           shared-kernel physical controller
```

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Research Context

The design follows the multimodal manipulation principle that sensor value depends on interaction conditions and reliability rather than a permanent modality hierarchy.

- **Wei et al., CoRL 2025 — SafeDiff: Ensuring Force Safety in Vision-Guided Robotic Manipulation via Implicit Tactile Calibration.** [OpenReview](https://openreview.net/forum?id=yeuA6M8JIX)
- **Hao et al., CoRL 2025 — Force-Modulated Visual Policy for Robot-Assisted Dressing with Arm Motions.** [OpenReview](https://openreview.net/forum?id=1HW2UhshIT)
- **Saxena, Sharma, and Kroemer, CoRL 2023 — Multi-Resolution Sensing for Real-Time Control with Vision-Language Models.** [OpenReview](https://openreview.net/forum?id=WuBv9-IGDUA)

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Next Step

With real robot logs, I would estimate the context-conditioned reliability model from observed sensor correctness, calibrate the trust scores, and evaluate source-selection accuracy, false-safe-lift rate, expected calibration error, degradation robustness, and end-to-end latency. I would then add timestamp-aware stale-sensor detection and hardware-specific sensor adapters while preserving the same arbitration, trace, gate, and physical-execution interfaces.

## Author

**Riya Basak**  
GitHub: [@AnnyaB](https://github.com/AnnyaB)

## Citation

If you reference this implementation, reproduce the evaluation, or build on the context-adaptive arbitration method, please cite the repository:

> Basak, R. (2026) *Context-Adaptive Sensor Trust Agent*. Software repository. Available at: https://github.com/AnnyaB/context-adaptive-sensor-trust-agent

```bibtex
@software{basak2026contextadaptivesensortrust,
  author  = {Basak, Riya},
  title   = {Context-Adaptive Sensor Trust Agent},
  year    = {2026},
  version = {1.0.0},
  url     = {https://github.com/AnnyaB/context-adaptive-sensor-trust-agent}
}
```

A machine-readable [`CITATION.cff`](./CITATION.cff) is included at the repository root so GitHub can expose **Cite this repository** directly.

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>

## Source Availability and Rights

Copyright © 2026 Riya Basak. All rights reserved. No open-source license is granted for the original source code in this repository. See [`COPYRIGHT.md`](./COPYRIGHT.md).

The Webots execution layer derives its runtime world from the Cyberbotics Webots R2025a `complete_apartment.wbt` installation and references Cyberbotics simulation assets. Third-party components remain governed by their original terms; see [`THIRD_PARTY_NOTICES.md`](./THIRD_PARTY_NOTICES.md).

## Contact

For implementation questions, reproducibility issues, research discussion, or reuse permissions, please open an issue in this repository or contact me through [GitHub](https://github.com/AnnyaB).

<p align="right"><a href="#context-adaptive-sensor-trust-agent">Back to top ↑</a></p>
