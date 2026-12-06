Multi-Stop Parking-Lot Navigation
A Python simulation that plans and visualizes a car's route through an occupancy-grid parking lot. It uses A* to plan four route legs, smooths the resulting paths, and simulates a car following them with a kinematic bicycle model and a pure-pursuit controller.

The current route order is A → C → D → E → B. A is the starting point; C, D, E, and B are the four destinations.

Features
Loads a scenario from one JSON file or from three separate input files.
Plans a grid route for each leg with A*.
Rounds grid-path corners to create a reference path.
Simulates steering and reduces speed during sharper turns.
Checks sampled points on the car's footprint for collisions.
Animates the explored cells, planned paths, car, and driven trajectory.
Stops with a CollisionError if it cannot accept a safe next movement.
Requirements
Python 3
NumPy
Matplotlib
Install the dependencies:

bash


python -m pip install numpy matplotlib
Input formats
Option 1: Single JSON file
Set USE_SINGLE_SCENARIO_FILE = True in the loader and provide a file named parking_scenario.json, or change SCENARIO_FILE to match your file name.

The example below illustrates the input format. Its route is not guaranteed to be feasible for the current vehicle model or controller.

json


{
  "occupancy_map": [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1]
  ],
  "obstacles": [
    {"row": 4, "col": 6}
  ],
  "destinations": {
    "A": [2, 2],
    "C": [2, 9],
    "D": [6, 9],
    "E": [6, 3],
    "B": [4, 3]
  }
}
The occupancy map is a rectangular array of 0 (drivable) and 1 (occupied) cells. Coordinates use zero-based [row, column] indexing. Obstacles are added on top of the occupancy map; they can be specified as a coordinate pair, an object with row and col, or a rectangular object with row, col, height, and width.

Destinations can be written as [row, column] or as objects containing row and col. All five labels are required. A destination must lie within the map on an unoccupied cell.

Option 2: Three separate files
Set USE_SINGLE_SCENARIO_FILE = False and configure these loader variables:

OCCUPANCY_MAP_FILE: CSV containing the rectangular grid of 0 and 1 values.
OBSTACLES_FILE: JSON containing an obstacle array, either directly or under the obstacles key.
DESTINATIONS_FILE: JSON containing the destination object, either directly or under the destinations key.
For example, an obstacles file can contain:

json


{
  "obstacles": [
    [4, 6],
    {"row": 3, "col": 8, "height": 2, "width": 1}
  ]
}
The destinations object uses the same format as in the single-file example.

Running the simulation
Add the input loader to the navigation program, replacing its generated-map and destination sections. Ensure it runs before route planning and visualization.
Create a scenario file using one of the formats above and set the loader's input mode and file names.
Run the Python script from the directory containing the input files. For example, if the script is named main.py:
bash


python main.py
Inspect the printed route information and the Matplotlib animation. The animation requires a working graphical display or a suitable notebook backend.
The loader validates map values, obstacle bounds, and destination cells. If no grid route exists, or if a simulated movement is predicted to collide, the program stops with an error. Adjusting the map, destinations, or vehicle settings may be necessary.

How it works
Load the scenario. Read the occupancy map, apply extra obstacles, and assemble the ordered stops.
Plan each leg. A* searches open cells in four directions using Manhattan distance as its heuristic.
Smooth the path. Collinear grid points are compressed and corners are rounded with quadratic Bézier curves. Candidate reference paths are sampled for collisions.
Simulate the car. A pure-pursuit controller selects a target on the reference path; the kinematic bicycle model updates position and heading. Speed is reduced during sharp steering.
Check and animate. Predicted car footprints are checked against obstacles. When simulation succeeds, the program animates search and driving.
Limitations
This is an educational simulation, not a safety-validated system for a real vehicle.
A* plans for open cells, not the car's heading or turning radius. A grid route or sampled smooth reference is not necessarily drivable.
Slowing down alone does not resolve infeasible turning geometry. Some inputs can still trigger a CollisionError.
Collision checking samples points on the car and discrete states rather than computing exact swept-volume intersections; it can miss some contacts.
In the current simulation, reaching a stop may snap the state to the exact destination without checking the intervening motion. A leg can also hit its step limit without explicitly reporting that it failed to arrive. Verify these behaviors before relying on completion messages.
Simulation is performed before animation, so an error during simulation can prevent the animation from appearing.
Potential improvements
Plan directly with vehicle heading and steering constraints, for example using Hybrid A*.
Start each leg from the car's actual previous final state, without snapping to a destination.
Report arrival and step-limit failures explicitly.
Use exact footprint intersection and swept-motion collision checks.
Add automated tests for input validation, route feasibility, collision handling, and stop-to-stop continuity.
