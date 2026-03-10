# Object Permanence Filter for Robust Tracking with Interactive Robots

Official code for the ICRA 2024 paper:

> **Object Permanence Filter for Robust Tracking with Interactive Robots**
> Shaoting Peng, Margaret X. Wang, Julie A. Shah, Nadia Figueroa

> University of Pennsylvania &nbsp;|&nbsp; Massachusetts Institute of Technology
> [[arXiv]](https://arxiv.org/abs/2403.08231) &nbsp;|&nbsp; [[Project Page]](https://opfilter.github.io/)

---

## Overview

The OPF incorporates the cognitive concept of *object permanence* — the understanding that objects continue to exist even when not perceivable — into a particle filter for robust multi-object, multi-agent robotic tracking. The key idea is to replace the standard update step with an **Object Permanence (OP) Update** whenever measurements are missing due to occlusion or sensor failure.

Each object is tracked as a 6-DoF state x_k = (x, y, z, θ, φ, ψ) ∈ ℝ⁶ using two independent particle sets for translation and rotation. For K objects, an ensemble of K interconnected OPFs share state estimates so each filter can reason about which visible object is the likely occluder.

The OP Update consists of four modules:

- **Dynamics Module**: Detects whether the object was moving before occlusion by comparing its translation and rotation trajectory over the last H frames. If moving, fits a degree-1 polynomial to the trajectory history and continuously extrapolates predicted positions as virtual measurements.
- **Occluder Module**: If the object was static, computes the Bhattacharyya distance between the occluded object and all other tracked objects to identify the most likely occluder(s). The occluder's observation is used as the virtual measurement. Handles both single- and multiple-occluder cases.
- **Uncertainty Module**: Scales the filter's covariance matrix Q by α_k = κ^v at each occluded timestep, where v is the object's velocity and κ ≈ 1.03. This produces an exponentially growing uncertainty that accurately reflects how much the estimate degrades over time.
- **Feedback Module**: Monitors overall filter uncertainty as U_PF = trace(Q̄). When U_PF exceeds a safety threshold ε_safe, the robot can slow down, switch to a safe mode, or alert the human operator — enabling safe and fluid HRI under occlusion.

---

## Repository Structure

```
OPF/
├── opf.py           # OPF_3d, PF_3d (baseline), OPF_2d implementations
├── utils.py         # Bhattacharyya distance, camera utilities, occlusion detection
├── test_opf.py      # Unit tests for all filter classes
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Installation

```bash
git clone https://github.com/shaotingpeng/OPF.git
cd OPF
pip install -r requirements.txt
```

---

## Quick Start

**1. Single object, 3D tracking (6-DoF)**

```python
from opf import OPF_3d
import numpy as np

obj = OPF_3d(num_particles=5000, name="cup")

# Measurement: [x, y, z, roll, pitch, yaw]
measurement = np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0])

# Object visible — standard particle filter step
obj.predict()
obj.update(measurement)
obj.systematic_resample()
obj.resample_from_index()
```

**2. Object occluded — object permanence update**

```python
# occluders: list of OPF_3d instances for currently visible objects
obj.predict()
obj.OP_update(occluders)
obj.systematic_resample()
obj.resample_from_index()
```

**3. Multi-object ensemble (K interconnected OPFs)**

```python
from opf import OPF_3d

filters = [OPF_3d(num_particles=5000, name=f"obj_{i}") for i in range(K)]

for t in range(T):
    for i, f in enumerate(filters):
        f.predict()
        if object_visible[i]:
            f.update(measurements[i])
        else:
            occluders = [filters[j] for j in range(K) if j != i and object_visible[j]]
            f.OP_update(occluders)
        f.systematic_resample()
        f.resample_from_index()
```

**4. 2D tracking**

```python
from opf import OPF_2d

obj = OPF_2d(num_particles=5000, name="marker")
measurement = np.array([0.1, 0.2])

obj.predict()
obj.update(measurement)
obj.systematic_resample()
obj.resample_from_index()
```

**5. Run unit tests**

```bash
python -m pytest test_opf.py -v
```

---

## Filters

| Class | Dimensions | Object Permanence | Description |
|---|---|---|---|
| `OPF_3d` | 6-DoF (xyz + rpy) | Yes | Main contribution |
| `PF_3d` | 6-DoF (xyz + rpy) | No | Standard particle filter baseline |
| `OPF_2d` | 2D (xy) | Yes | 2D variant |

---

## Citation

```bibtex
@INPROCEEDINGS{10611528,
  author={Peng, Shaoting and Wang, Margaret X. and Shah, Julie A. and Figueroa, Nadia},
  booktitle={2024 IEEE International Conference on Robotics and Automation (ICRA)}, 
  title={Object Permanence Filter for Robust Tracking with Interactive Robots}, 
  year={2024},
  pages={4909-4915},
  doi={10.1109/ICRA57147.2024.10611528}
}
```

---

## License

MIT License. See [LICENSE](LICENSE).
