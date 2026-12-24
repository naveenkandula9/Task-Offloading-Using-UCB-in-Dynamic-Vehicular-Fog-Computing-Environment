# Task Offloading Using UCB in Vehicular Fog Computing

This project simulates task offloading in a vehicular fog computing environment using SUMO. It includes a UCB1-based approach and matching algorithm implementations.

## Project contents

- `Input/ucb_matching.py` — UCB1 task-offloading simulation
- `Input/bipartite_matching.py` and `Input/bipartite_matching_fixed.py` — bipartite matching simulations
- `Input/hungarian_matching.py` — Hungarian matching simulation
- `Input/fn_10/`, `Input/fn_20/`, `Input/fn_30/` — SUMO scenario and result files

## Requirements

- Python
- SUMO
- Python packages: `numpy`, `openpyxl`, `sumolib`, and `traci`

Install the Python packages with:

```bash
pip install numpy openpyxl sumolib traci
