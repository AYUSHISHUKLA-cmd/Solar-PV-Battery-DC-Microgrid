# Standalone Solar PV–Battery DC Microgrid (400 V DC Bus Regulation)

Time-domain dynamic simulation in MATLAB of a **400 V standalone Solar PV–Lithium-Ion DC microgrid** featuring **Perturb & Observe (P&O) Maximum Power Point Tracking (MPPT)** and a **dual-loop PI-controlled bidirectional DC–DC converter** for energy storage management under cloud shading and load transients.

## System Architecture & Control Strategy

* **Solar PV Array + Boost Converter (P&O MPPT):** Tracks maximum power point dynamically across step changes in solar irradiance (`1000 W/m² → 500 W/m² → 900 W/m²`).
* **Bidirectional Buck–Boost Battery Interface (`240 V` Li-Ion Bank):**
  * **Outer Voltage Loop:** Regulates the `400 V` DC bus (`V_dc_ref = 400 V`) and generates the battery reference current `I_bat_ref`.
  * **Inner Current Loop:** Controls inductor current `I_bat` (`L · dI_bat/dt = V_bat - (1 - d)·V_dc - I_bat·R`) to switch seamlessly between **Buck (Charging)** when PV power exceeds load demand and **Boost (Discharging)** during cloud shading or load surges.

## Simulation Results

![Solar PV Battery DC Microgrid Simulation](pv_battery_microgrid.png)

## Operating Scenarios Tested (`0 – 1.2 s`)

| Time Window | Operating Condition | Irradiance / Load | Microgrid & Battery Response |
| :--- | :--- | :---: | :--- |
| **`0.0 – 0.4 s`** | Clear Sky, Surplus PV | `1000 W/m²` / `3.0 kW` | PV generates ~`4.5 kW`; battery enters **Buck Charging mode** (`I_bat < 0`) to store surplus energy |
| **`0.4 – 0.6 s`** | Sudden Cloud Shading | `500 W/m²` / `3.0 kW` | PV drops by ~50%; battery seamlessly reverses to **Boost Discharging mode** (`I_bat > 0`) |
| **`0.6 – 0.8 s`** | Cloud + Heavy Load Surge | `500 W/m²` / `5.5 kW` | Battery increases discharge current to support the `+83%` load step |
| **`0.8 – 1.2 s`** | Irradiance Recovery | `900 W/m²` / `5.5 kW` | Battery discharge current scales down smoothly as PV generation recovers |

