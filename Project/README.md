# Learned Dynamics Models vs. PID

Most of the work and code here is by [Utkarsh](https://github.com/hsirrk).

ELEC 442 term report. PID control reacts only to the error it can already see, so friction, gear compliance and payload changes limit how closely a robot joint follows a reference. This project compares three controllers on a simulated single joint built from the course RR arm model, with Stribeck friction, a compliant gear with backlash, and a tip payload.

| | Controller | Idea |
|---|---|---|
| **M1** | Tuned PID | Baseline, no model |
| **M2** | PID + neural network feedforward | A network predicts the torque the motion needs; PID corrects the rest |
| **M3** | Learned-model MPC (PETS style) | An ensemble of networks predicts the next state; CEM plans torques ahead |

Tasks: **T1** smooth sine tracking, **T2** stop-and-reverse moves, **T3** T1 with a payload the networks never saw.

## Results

RMS tracking error in mrad, mean ± std over 5 seeds, 20k training samples.

| | M1 PID | M2 PID + NN FF | M3 Learned MPC |
|---|---|---|---|
| T1 smooth | 17.55 ± 0.00 | 0.38 ± 0.10 | 0.44 ± 0.06 |
| T2 reversals | 16.06 ± 0.00 | 1.16 ± 0.19 | 0.47 ± 0.05 |
| T3 new payload | 24.85 ± 0.00 | 7.02 ± 0.09 | 12.12 ± 0.16 |
| Compute per step | 0.007 ms | 0.031 ms | 85.8 ms |

- Both learned methods cut the PID error by more than 90% on the nominal tasks, and about 5,000 samples (50 s of motion) are enough.
- M3 is best on reversals but is 8.6 times too slow for the 10 ms control period on one CPU core.
- On the unseen payload M2 degrades less than M3, because its PID part still corrects the missing torque.

The report, training data and trained models are not included here.

## References

1. A. Nagabandi, G. Kahn, R. S. Fearing, and S. Levine, "Neural network dynamics for model-based deep reinforcement learning with model-free fine-tuning," ICRA 2018. [arXiv:1708.02596](https://arxiv.org/abs/1708.02596)
2. K. Chua, R. Calandra, R. McAllister, and S. Levine, "Deep reinforcement learning in a handful of trials using probabilistic dynamics models," NeurIPS 2018. [arXiv:1805.12114](https://arxiv.org/abs/1805.12114)
