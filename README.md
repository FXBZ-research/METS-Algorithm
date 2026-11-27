# METS: Memetic Search for the Green Vehicle Routing Problem with Private Capacitated Refueling Stations (GrVRP-PCAFS)

**METS** is an open-source **memetic algorithm (MA)** designed to solve the *Green Vehicle Routing Problem with Private Capacitated Alternative Fuel Stations (GrVRP-PCAFS)*.  
It integrates **separate constraint-based tour segmentation**, **diversity–feasibility control**, and **efficient local search with constant-time evaluation mechanisms** to optimize large-scale sustainable routing problems.


---
## 📢 Citation Notice
---
# 🛠️ Erratum & Code Update Notice

We sincerely thank **Dr. Luka Matijević** and **Mateja Civkaroski** (Mathematical Institute of the Serbian Academy of Sciences and Arts) for carefully inspecting our code and results and bringing the following issues to our attention.

### 1. Bug Fix Affecting `S-Central_4` (`15_4`)
- **Issue:** An off-by-one indexing bug existed in `Efficient local search/NewRoute_m1.m` (lines 68–69) and `Efficient local search/NewRoute_m2.m` (line 79), where `dAll(node_addAfs, 1)` was referenced instead of `dAll(node_addAfs+1, 1)`.
- **Why only `S-Central_4` was affected:** Because all indices `>= n + 2` in `dAll` correspond to AFS clones, this bug stays completely silent whenever the current solution already contains at least one AFS visit. It can only affect feasibility when a solution has zero AFS visits at the moment `NewRoute_m1/m2` creates the first AFS route (`node_addAfs = n + 1`, inadvertently reading the distance of the last customer `C_n` to the depot instead of the AFS) *and* `C_n` happens to be substantially closer to the depot than the AFS. On `S-Central_4`, `C_15` is 17.28 miles closer to the depot than `S1`, causing 4 out of 30 runs (including the reported `947.98`) to underestimate Route 1's duration and appear feasible while actually exceeding `T_max = 7.0 h`.
- **Verification across all other instances:** We conducted an independent feasibility audit across all 60 benchmark instances and confirmed that **none of the other 59 instances** (the remaining 9 `S-Central`, all 30 `M-Central`, and all 20 `Beijing` instances) were affected—all their reported best solutions have zero distance drift and are strictly feasible under the private-station rescheduling model. All main conclusions of the paper remain unchanged.
- **Fix & Updated Results for `S-Central_4`:** This bug has been fixed in commit `dc32e61`. After re-running the 4 affected random seeds with the fixed code, the updated 30-run statistics for `S-Central_4` (Table II) are:

| Metric | Original (Paper) | Updated (Fixed) | GRASP (Re-implemented) |
| :--- | :---: | :---: | :---: |
| **Best** | ~~947.98~~ *(infeasible)* | **1098.49** | 1098.49 |
| **Avg ± Std** | ~~1086.91 ± 37.92~~ | **1100.56 ± 5.41** | 1128.93 ± 17.06 |
| **Worst** | ~~1099.24~~ | **1119.40** | 1167.85 |
| **Time-to-Best (s)** | ~~27.66~~ | **18.91** | 56.37 |
| **Imp. A vs. GRASP** | ~~-3.72%~~ | **-2.51%** *(p = 2.55×10⁻⁶)* | — |

Accordingly, across the 40 existing public benchmark instances (`S-Central` and `M-Central`), METS discovers **30 new best-known solutions** (all 30 `M-Central` instances) rather than 31.

### 2. Fix in `Main_METS.m`
- **Issue & Fix:** Because of uploading the wrong `Main_METS.m` (lines 135 and 137), the variable `tsp` was mistakenly passed to `split_Dmax` and `split_Tmax` instead of `offspring_tsp`. We have updated the correct file.

### Notice
our paper on **METS** has now been published in **IEEE Transactions on Evolutionary Computation**.  
If you use METS in your research, please kindly **cite our work** — this is very important for us. Thank you!

---

<details>
<summary><strong> Plain Text (IEEE)</strong></summary>
  
```plain text (IEEE)
R. Xu, X. Fan, S. Liu, W. Chen and K. Tang, "Memetic Search for Green Vehicle Routing Problem With Private Capacitated Refueling Stations," in IEEE Transactions on Evolutionary Computation, doi: 10.1109/TEVC.2025.3639252.
```

</details>

---

<details>
<summary><strong> GB/T 7714</strong></summary>
  
```GB/T 7714
~~~
```

</details>

---

<details>
<summary><strong>📚 BibTeX</strong></summary>

```bibtex
@ARTICLE{11271862,
  author={Xu, Rui and Fan, Xing and Liu, Shengcai and Chen, Wenjie and Tang, Ke},
  journal={IEEE Transactions on Evolutionary Computation}, 
  title={Memetic Search for Green Vehicle Routing Problem With Private Capacitated Refueling Stations}, 
  year={2025},
  volume={},
  number={},
  pages={1-1},
  keywords={Benchmark testing;Vehicle routing;Memetics;Fuels;Evolutionary computation;Logistics;Green products;Energy states;Search problems;Urban areas;Private capacitated alternative fuel stations;green vehicle routing problem;memetic algorithms;alternative fuel vehicle},
  doi={10.1109/TEVC.2025.3639252}
}
```

</details>

---

<details>
<summary><strong>📑 RIS</strong></summary>

```ris
TY  - JOUR
TI  - Memetic Search for Green Vehicle Routing Problem With Private Capacitated Refueling Stations
T2  - IEEE Transactions on Evolutionary Computation
SP  - 1
EP  - 1
AU  - R. Xu
AU  - X. Fan
AU  - S. Liu
AU  - W. Chen
AU  - K. Tang
PY  - 2025
DO  - 10.1109/TEVC.2025.3639252
JO  - IEEE Transactions on Evolutionary Computation
IS  - 
SN  - 1941-0026
VO  - 
VL  - 
JA  - IEEE Transactions on Evolutionary Computation
Y1  - 
ER  - 
```

</details>

---

**📌 Published paper:**  
https://ieeexplore.ieee.org/document/11271862

---

## 🧩 Overview

The GrVRP-PCAFS extends the classical green vehicle routing problem by considering the **limited capacity** of refueling or charging stations, where only a limited number of vehicles can refuel simultaneously while others must wait.  
This creates additional challenges in managing **route duration limits**, **refueling schedules**, and **station congestion**.

**METS** addresses these challenges by balancing exploration and exploitation through three core components:

1. **Separate Constraint-based Tour Segmentation (SCTS)**  
   Splits a giant tour into multiple feasible routes using a *single constraint* (either route duration or driving range).  
   This separation promotes population diversity and exploration efficiency.

2. **Comprehensive Fitness Evaluation Function**  
   Integrates route cost, constraint violations (overtime, over-mileage, and over-capacity), and diversity contribution.  
   Adaptive penalty parameters dynamically control the trade-off between feasibility and diversity.

3. **Efficient Local Search with Conditional AFS Insertion (CAI)**  
   Introduces CAI-based move operators that automatically decide when to insert refueling stations.  
   Constant-time (\(O(1)\)) move evaluation significantly accelerates local search.

---

## 🚀 Features

- **Exploration:**  
  Diverse population generation via the SCTS strategy.

- **Exploitation:**  
  CAI-based local search with constant-time evaluation for efficient neighborhood exploration.

- **Adaptivity:**  
  Dynamic penalty control for constraint violations to maintain feasible yet diverse populations.

- **Performance Highlights:**  
  - Sets **31 new best-known solutions** across 40 public GrVRP-PCAFS benchmarks.  
  - Outperforms GRASP, CP-Proactive, and the general-purpose Hexaly solver.  
  - Scales to **1,000-customer real-world instances** from JD Logistics.

---

## ⚙️ Installation & Usage

1. **Prerequisites**  
   MATLAB R2022a or later is required.

2. **Clone the repository**
   ```bash
   git clone https://github.com/Fanxing1999/METS.git
   
3. **Add the project folder to MATLAB's path**
   ```bash
   addpath(genpath('METS'));
4. **Run the test program to verify the setup**
   ```bash
   test;

## Test Instances
The test instances are located in the `METS\Instances` folder. These include:

- **Instances with 15 to 100 customers**:
  These instances are based on the public instances from the following reference:  
  *Bruglieri, M., Ferone, D., Festa, P. & Pisacane, O. (2022). A GRASP with penalty objective function for the Green Vehicle Routing Problem with Private Capacitated Stations, to appear on Computers and Operations Research.*  
  We provide `.mat` files that include all necessary information from the referenced instances.

- **New larger instances**:
  A newly introduced large-scale benchmark set based on real-world data from Beijing. 
  It represents realistic urban delivery scenarios, with customer sizes ranging from 200 to 1,000.
  This set enables evaluation of algorithm scalability under real-world operational constraints.

You can adjust the parameters in the `METS\test.m` file to run the algorithm on different instances.

## ⚙️ Solver Implementations (Python)

Two independent Python models are provided for reproducing the mathematical formulations and solver integrations described in the paper:

File	Description
GrVRP_PCAFS_MILP.py — Implements the MILP formulation of the GrVRP-PCAFS for direct use with Hexaly (a general-purpose global optimization solver). 
GrVRP_PCAFS_HEXALY.py — Implements the Hexaly formulation, leveraging Hexaly’s native modeling features (sets, lists and arrays). This version follows the solver-recommended modeling practices for routing problems. 

## 🔧 Running the models
Both scripts run independently on .mat instance files:

1. **Run the Hexaly formulation**  
   ```bash
   cmd = [sys.executable, "GrVRP_PCAFS_HEXALY.py", "--mat_file", mat_path, "--time_limit", str(time_limit)]

2. **Run the direct MILP formulation**  
   ```bash
   cmd = [sys.executable, "GrVRP_PCAFS_MILP.py", "--mat_file", mat_path, "--time_limit", str(time_limit)]

## License
This project is licensed under the MIT License. For more details, see the LICENSE file.





















