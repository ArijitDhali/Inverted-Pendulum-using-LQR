
## Setup

```
pip install -r requirements.txt
```

## Files

| File                    | Description                          |
|-------------------------|--------------------------------------|
| `controller.py`         | Main controller — LQR implementation |
| `inverted_pendulum.xml` | Official environment (unmodified)    |
| `test_harness.py`       | Local evaluation script              |
| `report.pdf`            | Mathematical derivation              |
| `requirements.txt`      | Dependencies                         |

## Run Local Evaluation

```python3 test_harness.py
```

## Controller Interface

```
from controller import Controller
ctrl = Controller()
action = ctrl.act(obs)  # obs: [cart_pos, cart_vel, pole_angle, pole_vel]
```
