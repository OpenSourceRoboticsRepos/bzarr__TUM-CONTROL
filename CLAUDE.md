# CLAUDE.md

TUM-CONTROL is a Python simulation framework for nonlinear MPC of an autonomous vehicle (VW T7, "EDGAR"):
an MPC written with acados follows a race line in closed loop with a separate single-track vehicle model.

## Architecture

- `main.py`: closed loop (planner emulator, `MPC.solve`, vehicle step, state estimation noise, logger).
  The controller is chosen by commenting imports; everything else comes from `Config/EDGAR/*.yaml`.
- `Model_Predictive_Controller/Nominal_NMPC`: nominal NMPC (8 states, ERK).
- `Model_Predictive_Controller/Stochastic_NMPC`: SNMPC with Polynomial Chaos Expansion; the state holds the
  mean and 10 samples (88 states). `uncertainty_propagation_horizon` is in nodes of 0.08 s; `gamma` is the
  allowed probability p of violation, so the robustification factor is `kappa = sqrt((1 - p) / p)`.
- `Model_Predictive_Controller/Reduced_Robustified_NMPC`: R2NMPC (default of `main.py`).
- `Vehicle_Simulator`: plant (CasADi RK4). `Utils`: planner emulator, noise, logging, plots.
- `Learning_To_Adapt/SafeRL_WMPC`: weights-varying MPC (IV 2024 paper) with trained PPO policies. This is not
  the adaptive SNMPC of the IROS 2024 paper; that agent is "coming soon" in the README and not in the repository.
- `Papers_Plots/ACC24_SNMPC`: plot scripts of the ACC 2024 paper and the authors' logs (`full_logs.npz`),
  which contain the noise realisation and can be replayed.

## Docker

- `Dockerfile`: python 3.9, acados v0.4.3 with BLASFEO and HPIPM from source, CPU only.
- `docker/run_case.py`: one headless closed-loop run, options on the command line, saves the states.
- `docker/list_cases.py`, `docker/run_all.sh`: all cases of the replication.
- `docker/metrics.py`, `docker/evaluate.py`: own metrics and comparison with the two papers.
- `docker/run_demo.sh`: default command.

```bash
docker build -t tum-control:demo .
docker run --rm tum-control:demo
```

## Gotchas

- `enable_WMPC: True` in `MPC_params.yaml` needs stable-baselines3, which `requirements.txt` does not list
  (nor torch). The two SNMPC papers use the static weights: set it to `False`.
- `reintialize_solver` (after a failed solve) stores the OCP object in `costfunction_type`, so the reference is
  not updated any more; `run_case.py` restores the value (`--upstream-reinit` keeps the upstream behaviour).
- acados writes `c_generated_code/` and the JSON file to the current directory, and the JSON of the SNMPC is a
  tracked file: run from another directory.
