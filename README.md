# Multi-Stop Parking-Lot Navigation

A Python simulation that plans and visualizes a car's route through an occupancy-grid parking lot. It uses **A\*** to plan four route legs, smooths the resulting paths, and simulates a vehicle following them using a **kinematic bicycle model** and a **pure-pursuit controller**.

> **Current Route Order:** `A → C → D → E → B`  
> *(Starts at **A** and sequentially visits **C**, **D**, **E**, and **B**)*

---

## ✨ Features

* **Flexible Input Loading:** Supports loading scenarios from a single unified JSON file or three separate CSV/JSON files.
* **Grid-Based Pathfinding:** Plans a route for each leg using A* search.
* **Path Smoothing:** Rounds grid-path corners using quadratic Bézier curves to generate a drivable reference path.
* **Realistic Vehicle Simulation:** Simulates steering via a kinematic bicycle model and reduces speed dynamically during sharp turns.
* **Collision Detection:** Checks sampled points along the car's footprint against obstacles and halts with a `CollisionError` if no safe movement is available.
* **Visual Animation:** Animates explored A* cells, planned reference paths, vehicle movement, and the driven trajectory.

---

## 📋 Requirements

* **Python 3**
* **NumPy**
* **Matplotlib**

Install the required dependencies:

```bash
python -m pip install numpy matplotlib
```

---

## 📂 Input Formats

The simulation supports two input configurations depending on your workflow.

### Option 1: Single JSON File *(Default)*

Set `USE_SINGLE_SCENARIO_FILE = True` in the loader and provide a file named `parking_scenario.json` (or update `SCENARIO_FILE` to match your filename).

> **Note:** The example below illustrates the required schema. Its specific route is not guaranteed to be feasible for the default vehicle model or controller settings.

```json
{
  "occupancy_map": [,
 ,
 ,
 ,
 ,
 ,
 ,
 ,
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1]
  ],
  "obstacles": [
    {"row": 4, "col": 6}
  ],
  "destinations": {
    "A":,
    "C":,
    "D":,
    "E":,
    "B": [4, 3]
  }
}
```

#### Schema Rules
* **`occupancy_map`**: A rectangular 2D array of `0` (drivable) and `1` (occupied) cells using zero-based `[row, column]` indexing.
* **`obstacles`**: Overlaid onto the occupancy map. Accepts coordinate pairs (`[row, col]`), point objects (`{"row": 4, "col": 6}`), or rectangular blocks (`{"row": 3, "col": 8, "height": 2, "width": 1}`).
* **`destinations`**: Accepts `[row, column]` arrays or `{"row": r, "col": c}` objects. All five labels (`A`, `B`, `C`, `D`, `E`) are required and must lie on unoccupied cells within map bounds.

---

### Option 2: Three Separate Files

Set `USE_SINGLE_SCENARIO_FILE = False` and configure these variables in the loader:

| Variable | Format | Description |
| :--- | :--- | :--- |
| `OCCUPANCY_MAP_FILE` | `.csv` | Rectangular grid of `0` and `1` values. |
| `OBSTACLES_FILE` | `.json` | Array of obstacles (at the root level or under an `"obstacles"` key). |
| `DESTINATIONS_FILE` | `.json` | Destination object (at the root level or under a `"destinations"` key). |

**Example `obstacles.json`:**
```json
{
  "obstacles": [,
    {"row": 3, "col": 8, "height": 2, "width": 1}
  ]
}
```
*(The destinations file follows the exact same format as the `destinations` block in Option 1.)*

---

## 🚀 Running the Simulation

1. **Integrate the Loader:** Add the input loader to the navigation program, replacing its generated-map and destination sections so it runs prior to route planning and visualization.
2. **Prepare Scenario Data:** Create your scenario file(s) using one of the formats above and configure the loader's input mode and filenames.
3. **Execute the Script:** Run the program from the directory containing your input files (assuming the main script is `main.py`):

```bash
python main.py
```

4. **Inspect Output:** Review the printed route diagnostics in the console and observe the Matplotlib animation *(requires a working graphical display or a compatible notebook backend)*.

> **Troubleshooting Errors:** The loader validates map values, obstacle bounds, and destination cells. If no valid grid path exists, or if a simulated movement predicts a collision, execution halts with an error. You may need to adjust the map layout, destination coordinates, or vehicle parameters.

---

## ⚙️ How It Works

1. **Load Scenario:** Reads the occupancy grid, overlays additional obstacles, and sequences the stops.
2. **Plan Each Leg:** Runs 4-directional A* search across open cells using Manhattan distance as the heuristic.
3. **Smooth the Path:** Compresses collinear grid segments, rounds corners with quadratic Bézier curves, and samples candidate reference paths for collisions.
4. **Simulate Vehicle Dynamics:** Uses a pure-pursuit controller to track lookahead targets along the reference path while updating vehicle pose via a kinematic bicycle model (automatically throttling down during sharp turns).
5. **Validate & Animate:** Evaluates predicted vehicle footprints against obstacles. Once the full simulation succeeds, Matplotlib animates the search process and vehicle trajectory.

---

## ⚠️ Limitations

* **Educational Use Only:** This simulation is a conceptual prototype and is not safety-validated for real-world autonomous driving.
* **Non-Holonomic Constraints:** Standard A* plans over grid cells without accounting for vehicle heading or minimum turning radius; a valid grid route is not guaranteed to be kinematically drivable.
* **Turning Geometry:** Reducing speed during sharp turns cannot compensate for physically infeasible turn radii, which may still trigger a `CollisionError`.
* **Discrete Collision Sampling:** Collision checks sample discrete points on the vehicle footprint rather than computing exact swept-volume intersections, meaning minor edge contacts can occasionally be missed.
* **Destination Snapping & Step Limits:** Reaching a waypoint may snap the vehicle state directly to the target without validating the final micro-motion, and legs hitting their maximum step limit may exit without explicitly logging an arrival failure.
* **Post-Simulation Rendering:** Animation runs only after the simulation completes; any runtime error during simulation prevents the visual window from rendering.

---

## 🛠️ Potential Improvements

* **Kinodynamic Planning:** Replace standard A* with **Hybrid A\*** to plan directly with vehicle heading and steering constraints.
* **Continuous Leg Transitions:** Initialize each new route leg from the vehicle's exact final state rather than snapping to destination coordinates.
* **Explicit Status Reporting:** Add clear logging and error handling for waypoint arrival failures and step-limit timeouts.
* **Swept-Volume Collision Checking:** Upgrade point-sampling to exact polygon/swept-area intersection checks.
* **Automated Test Suite:** Add unit and integration tests covering schema validation, route feasibility, collision detection, and multi-leg continuity.
