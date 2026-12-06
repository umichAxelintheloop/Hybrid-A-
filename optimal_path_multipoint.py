# Axel Aguilar 12-6-2026

import heapq
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
from matplotlib.transforms import Affine2D


# ============================================================
# PARKING LOT MAP
# 0 = road / drivable space
# 1 = wall, parked vehicle, or obstacle
# ============================================================

ROWS = 23
COLS = 46

parking_map = np.zeros((ROWS, COLS), dtype=int)

# Outer walls
parking_map[0, :] = 1
parking_map[-1, :] = 1
parking_map[:, 0] = 1
parking_map[:, -1] = 1

# Two-cell-tall parking blocks leave three-cell-tall roads.
parking_row_groups = [
    (3, 4),
    (8, 9),
    (13, 14),
    (18, 19),
]

# Five-cell-wide vertical driving lanes.
drive_lanes = [4, 12, 20, 28, 36, 40]

for row_start, row_end in parking_row_groups:
    for row in range(row_start, row_end + 1):
        parking_map[row, 1:COLS - 1] = 1

        for lane in drive_lanes:
            parking_map[row, lane:lane + 5] = 0

# Open parking spots for visual variety.
free_spaces = [
    (3, 8), (3, 9),
    (4, 17), (4, 18),
    (8, 23), (8, 24),
    (9, 33), (9, 34),
    (13, 7), (13, 8),
    (14, 25), (14, 26),
    (18, 15), (18, 16),
    (19, 31), (19, 32),
]

for row, col in free_spaces:
    parking_map[row, col] = 0


# ============================================================
# CAR DIMENSIONS AND BICYCLE MODEL SETTINGS
# ============================================================

CAR_LENGTH = 0.84
CAR_WIDTH = 0.44
SAFETY_MARGIN = 0.05

WHEELBASE = 0.46
MAX_SPEED = 1.5
MIN_SPEED = 0.20
TIME_STEP = 0.04
MAX_STEERING_ANGLE = math.radians(34)
LOOKAHEAD_DISTANCE = 0.52


# ============================================================
# START AND DESTINATIONS
# Travel order: A -> C -> D -> E -> B
# ============================================================

start = (2, 2)
final_goal = (20, 42)

parking_map[start] = 0
parking_map[final_goal] = 0


# ============================================================
# COLLISION DETECTION
# ============================================================

class CollisionError(RuntimeError):
    """Raised when the car would collide with an obstacle."""
    pass


def car_footprint_points(x, y, yaw):
    """
    Return multiple points covering the full rectangular vehicle body.
    """
    half_length = CAR_LENGTH / 2 + SAFETY_MARGIN
    half_width = CAR_WIDTH / 2 + SAFETY_MARGIN

    length_samples = np.linspace(-half_length, half_length, 9)
    width_samples = np.linspace(-half_width, half_width, 5)

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    points = []

    for local_x in length_samples:
        for local_y in width_samples:
            world_x = x + local_x * cos_yaw - local_y * sin_yaw
            world_y = y + local_x * sin_yaw + local_y * cos_yaw
            points.append((world_x, world_y))

    return points


def car_has_collision(x, y, yaw, grid):
    """
    Return True if any portion of the car touches a wall, parked car,
    obstacle, or position outside the parking-lot map.
    """
    for point_x, point_y in car_footprint_points(x, y, yaw):
        col = int(np.floor(point_x + 0.5))
        row = int(np.floor(point_y + 0.5))

        outside_map = (
            row < 0
            or row >= grid.shape[0]
            or col < 0
            or col >= grid.shape[1]
        )

        if outside_map:
            return True

        if grid[row, col] == 1:
            return True

    return False


# ============================================================
# A* SEARCH
# ============================================================

def heuristic(a, b):
    """Manhattan-distance heuristic."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def get_neighbors(node, grid):
    """Return valid four-directional road neighbors."""
    row, col = node

    directions = [
        (-1, 0),
        (1, 0),
        (0, -1),
        (0, 1),
    ]

    neighbors = []

    for row_change, col_change in directions:
        new_row = row + row_change
        new_col = col + col_change

        if (
            0 <= new_row < grid.shape[0]
            and 0 <= new_col < grid.shape[1]
            and grid[new_row, new_col] == 0
        ):
            neighbors.append((new_row, new_col))

    return neighbors


def a_star(grid, start_position, goal_position):
    """Find the shortest route between two drivable cells."""
    priority_queue = []
    heapq.heappush(priority_queue, (0, start_position))

    came_from = {}
    g_cost = {start_position: 0}
    visited_order = []
    closed_set = set()

    while priority_queue:
        _, current = heapq.heappop(priority_queue)

        if current in closed_set:
            continue

        closed_set.add(current)
        visited_order.append(current)

        if current == goal_position:
            path = [current]

            while current in came_from:
                current = came_from[current]
                path.append(current)

            path.reverse()
            return path, visited_order

        for neighbor in get_neighbors(current, grid):
            new_g_cost = g_cost[current] + 1

            if neighbor not in g_cost or new_g_cost < g_cost[neighbor]:
                g_cost[neighbor] = new_g_cost
                came_from[neighbor] = current

                f_cost = new_g_cost + heuristic(neighbor, goal_position)
                heapq.heappush(priority_queue, (f_cost, neighbor))

    return [], visited_order


# ============================================================
# RANDOM DESTINATION POINTS C, D, AND E
# ============================================================

RANDOM_SEED = 17
# Change to RANDOM_SEED = None for different random points each run.

rng = np.random.default_rng(RANDOM_SEED)


def is_safe_stop(grid_position, grid):
    """
    A destination is valid only if the car fits in this location
    at multiple orientations.
    """
    row, col = grid_position

    test_headings = np.linspace(
        0,
        2 * math.pi,
        16,
        endpoint=False
    )

    for yaw in test_headings:
        if car_has_collision(col, row, yaw, grid):
            return False

    return True


def get_reachable_cells(grid, origin):
    """Find every road cell connected to the starting position."""
    visited = set()
    queue = [origin]

    while queue:
        current = queue.pop(0)

        if current in visited:
            continue

        visited.add(current)

        for neighbor in get_neighbors(current, grid):
            if neighbor not in visited:
                queue.append(neighbor)

    return list(visited)


def far_enough(candidate, existing_points, minimum_distance=7):
    """Keep route stops sufficiently separated."""
    for point in existing_points:
        if math.dist(candidate, point) < minimum_distance:
            return False

    return True


reachable_cells = get_reachable_cells(parking_map, start)

candidate_cells = [
    cell
    for cell in reachable_cells
    if (
        cell != start
        and cell != final_goal
        and is_safe_stop(cell, parking_map)
    )
]

rng.shuffle(candidate_cells)

random_stops = []

for candidate in candidate_cells:
    if far_enough(candidate, [start, final_goal] + random_stops):
        random_stops.append(candidate)

    if len(random_stops) == 3:
        break

if len(random_stops) < 3:
    raise RuntimeError(
        "Unable to generate three safe random destination points."
    )

point_c, point_d, point_e = random_stops

route_stops = [
    ("A", start),
    ("C", point_c),
    ("D", point_d),
    ("E", point_e),
    ("B", final_goal),
]


# ============================================================
# FIND A* ROUTES FOR A -> C -> D -> E -> B
# ============================================================

all_grid_paths = []
all_visited_cells = []

for index in range(len(route_stops) - 1):
    start_label, start_position = route_stops[index]
    end_label, end_position = route_stops[index + 1]

    route, visited = a_star(
        parking_map,
        start_position,
        end_position
    )

    if not route:
        raise RuntimeError(
            f"No A* route found from {start_label} to {end_label}."
        )

    all_grid_paths.append(route)
    all_visited_cells.extend(visited)

unique_visited_cells = []
seen_cells = set()

for cell in all_visited_cells:
    if cell not in seen_cells:
        unique_visited_cells.append(cell)
        seen_cells.add(cell)


# ============================================================
# PATH SMOOTHING
# ============================================================

def grid_to_world(grid_position):
    """Convert (row, column) to continuous (x, y) coordinates."""
    row, col = grid_position
    return np.array([float(col), float(row)])


def compress_collinear_path(grid_path):
    """
    Keep path endpoints and direction changes while removing repeated
    straight-line grid cells.
    """
    if len(grid_path) <= 2:
        return [grid_to_world(point) for point in grid_path]

    compressed = [grid_to_world(grid_path[0])]

    previous_direction = (
        grid_path[1][0] - grid_path[0][0],
        grid_path[1][1] - grid_path[0][1]
    )

    for index in range(1, len(grid_path) - 1):
        current_direction = (
            grid_path[index + 1][0] - grid_path[index][0],
            grid_path[index + 1][1] - grid_path[index][1]
        )

        if current_direction != previous_direction:
            compressed.append(grid_to_world(grid_path[index]))

        previous_direction = current_direction

    compressed.append(grid_to_world(grid_path[-1]))

    return compressed


def interpolate_line(point_a, point_b, spacing=0.06):
    """Create evenly spaced points along a straight route segment."""
    distance = np.linalg.norm(point_b - point_a)
    sample_count = max(int(distance / spacing), 2)

    return [
        point_a + t * (point_b - point_a)
        for t in np.linspace(0, 1, sample_count, endpoint=False)
    ]


def create_rounded_path(waypoints, corner_radius=0.28, spacing=0.06):
    """
    Smooth each A* corner with a conservative Bézier curve.
    """
    if len(waypoints) < 3:
        return np.array(waypoints)

    smooth_route = []
    previous_exit = waypoints[0]

    for index in range(1, len(waypoints) - 1):
        previous_point = waypoints[index - 1]
        current_point = waypoints[index]
        next_point = waypoints[index + 1]

        incoming_vector = current_point - previous_point
        outgoing_vector = next_point - current_point

        incoming_length = np.linalg.norm(incoming_vector)
        outgoing_length = np.linalg.norm(outgoing_vector)

        if incoming_length == 0 or outgoing_length == 0:
            continue

        incoming_unit = incoming_vector / incoming_length
        outgoing_unit = outgoing_vector / outgoing_length

        usable_radius = min(
            corner_radius,
            incoming_length * 0.30,
            outgoing_length * 0.30
        )

        corner_entry = current_point - incoming_unit * usable_radius
        corner_exit = current_point + outgoing_unit * usable_radius

        smooth_route.extend(
            interpolate_line(
                previous_exit,
                corner_entry,
                spacing
            )
        )

        curve_steps = max(int(usable_radius * 20), 6)

        for t in np.linspace(0, 1, curve_steps, endpoint=False):
            curve_point = (
                (1 - t) ** 2 * corner_entry
                + 2 * (1 - t) * t * current_point
                + t ** 2 * corner_exit
            )

            smooth_route.append(curve_point)

        previous_exit = corner_exit

    smooth_route.extend(
        interpolate_line(
            previous_exit,
            waypoints[-1],
            spacing
        )
    )

    smooth_route.append(waypoints[-1])

    return np.array(smooth_route)


def reference_path_is_safe(reference_path, grid):
    """
    Validate the entire smoothed route against the car footprint.
    """
    for index in range(len(reference_path) - 1):
        point = reference_path[index]
        next_point = reference_path[index + 1]

        direction = next_point - point
        yaw = math.atan2(direction[1], direction[0])

        if car_has_collision(point[0], point[1], yaw, grid):
            return False

    return True


def create_safe_reference_path(grid_path, grid):
    """
    Generate a smoothed path with progressively smaller curves until
    a collision-free car trajectory reference is found.
    """
    waypoints = compress_collinear_path(grid_path)

    possible_corner_radii = [
        0.35,
        0.28,
        0.20,
        0.14,
        0.08,
    ]

    for radius in possible_corner_radii:
        candidate_path = create_rounded_path(
            waypoints,
            corner_radius=radius,
            spacing=0.06
        )

        if reference_path_is_safe(candidate_path, grid):
            return candidate_path

    raise CollisionError(
        "No collision-free curved reference path could be created."
    )


smooth_paths = []

for grid_path in all_grid_paths:
    smooth_paths.append(
        create_safe_reference_path(
            grid_path,
            parking_map
        )
    )


# ============================================================
# KINEMATIC BICYCLE MODEL
# ============================================================

def wrap_angle(angle):
    """Normalize an angle to the range [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def find_target_index(x, y, route, lookahead_distance):
    """Find a point ahead of the car for pure-pursuit steering."""
    car_position = np.array([x, y])

    distances = np.linalg.norm(route - car_position, axis=1)
    nearest_index = int(np.argmin(distances))

    target_index = nearest_index

    while target_index < len(route) - 1:
        target_distance = np.linalg.norm(
            route[target_index] - car_position
        )

        if target_distance >= lookahead_distance:
            break

        target_index += 1

    return target_index


def speed_for_steering(steering_angle):
    """
    Reduce speed substantially during sharp turns.
    """
    steering_ratio = abs(steering_angle) / MAX_STEERING_ANGLE
    steering_ratio = np.clip(steering_ratio, 0.0, 1.0)

    speed = MAX_SPEED * (1.0 - 0.78 * steering_ratio)

    return max(speed, MIN_SPEED)


def simulate_car(route, grid, initial_yaw=None):
    """
    Follow a smooth path using a kinematic bicycle model.

    If a collision is predicted, the simulation slows down by reducing
    the step size. If no safe movement can be found, the program stops.
    """
    x, y = route[0]

    if initial_yaw is None:
        initial_direction = route[1] - route[0]
        yaw = math.atan2(
            initial_direction[1],
            initial_direction[0]
        )
    else:
        yaw = initial_yaw

    if car_has_collision(x, y, yaw, grid):
        raise CollisionError(
            "Collision detected at the initial car position."
        )

    states = [(x, y, yaw, 0.0)]

    for simulation_step in range(10000):
        target_index = find_target_index(
            x,
            y,
            route,
            LOOKAHEAD_DISTANCE
        )

        target_x, target_y = route[target_index]

        desired_heading = math.atan2(
            target_y - y,
            target_x - x
        )

        heading_error = wrap_angle(desired_heading - yaw)

        steering_angle = math.atan2(
            2 * WHEELBASE * math.sin(heading_error),
            LOOKAHEAD_DISTANCE
        )

        steering_angle = np.clip(
            steering_angle,
            -MAX_STEERING_ANGLE,
            MAX_STEERING_ANGLE
        )

        nominal_speed = speed_for_steering(steering_angle)
        accepted_move = False

        # If the next move is unsafe, reduce the speed repeatedly.
        for slowdown_attempt in range(12):
            speed = nominal_speed * (0.5 ** slowdown_attempt)

            if speed < 0.002:
                break

            next_x = x + speed * math.cos(yaw) * TIME_STEP
            next_y = y + speed * math.sin(yaw) * TIME_STEP

            next_yaw = yaw + (
                speed
                / WHEELBASE
                * math.tan(steering_angle)
                * TIME_STEP
            )

            next_yaw = wrap_angle(next_yaw)

            if not car_has_collision(next_x, next_y, next_yaw, grid):
                accepted_move = True
                break

        # Stop the Python program when there is no collision-free move.
        if not accepted_move:
            raise CollisionError(
                f"Collision predicted at simulation step "
                f"{simulation_step}. Program stopped before impact. "
                f"Car position: ({x:.2f}, {y:.2f})"
            )

        x = next_x
        y = next_y
        yaw = next_yaw

        states.append((x, y, yaw, steering_angle))

        distance_to_goal = np.linalg.norm(
            np.array([x, y]) - route[-1]
        )

        if (
            target_index >= len(route) - 2
            and distance_to_goal < 0.18
        ):
            destination_x, destination_y = route[-1]

            states.append(
                (
                    destination_x,
                    destination_y,
                    yaw,
                    0.0
                )
            )

            break

    return states


# ============================================================
# SIMULATE A -> C -> D -> E -> B
# ============================================================

car_states = []
state_targets = []
current_yaw = None

for route_index, smooth_path in enumerate(smooth_paths):
    destination_label = route_stops[route_index + 1][0]

    segment_states = simulate_car(
        smooth_path,
        parking_map,
        initial_yaw=current_yaw
    )

    current_yaw = segment_states[-1][2]

    for state in segment_states:
        car_states.append(state)
        state_targets.append(destination_label)

    pause_frames = 15 if destination_label != "B" else 30

    for _ in range(pause_frames):
        car_states.append(segment_states[-1])
        state_targets.append(destination_label)


# ============================================================
# PRINT ROUTE DETAILS
# ============================================================

print("\nMULTI-STOP CAR ROUTE")
print("=" * 65)

for label, position in route_stops:
    print(f"Point {label}: {position}")

print("\nTravel order: A -> C -> D -> E -> B")
print("Collision detection: ENABLED")
print("Automatic turn slowdown: ENABLED")

for index, route in enumerate(all_grid_paths):
    start_label = route_stops[index][0]
    end_label = route_stops[index + 1][0]

    print(f"\nRoute {start_label} -> {end_label}:")
    print(" -> ".join(str(point) for point in route))


# ============================================================
# VISUALIZATION
# ============================================================

display_map = parking_map.copy()

colors = [
    "#FFFFFF",  # 0: road
    "#343A40",  # 1: obstacle
    "#BDE0FE",  # 2: A* explored
    "#FFD43B",  # 3: unused
    "#51CF66",  # 4: start
    "#FF8787",  # 5: stops
]

cmap = ListedColormap(colors)

fig, ax = plt.subplots(figsize=(12, 6))

image = ax.imshow(
    display_map,
    cmap=cmap,
    vmin=0,
    vmax=5,
    interpolation="nearest",
    origin="lower",
    aspect="equal"
)

ax.set_title(
    "Collision-Safe A* Car Navigation: A → C → D → E → B",
    fontsize=14,
    fontweight="bold"
)

ax.set_xlabel("Parking Lot Column")
ax.set_ylabel("Parking Lot Row")

ax.set_xticks(np.arange(0, COLS, 5))
ax.set_yticks(np.arange(0, ROWS, 5))
ax.grid(which="major", color="#777777", linewidth=0.4, alpha=0.45)

for label, position in route_stops:
    row, col = position

    if label == "A":
        display_map[row, col] = 4
    else:
        display_map[row, col] = 5

    ax.text(
        col,
        row,
        label,
        ha="center",
        va="center",
        fontsize=9,
        fontweight="bold",
        color="black",
        zorder=12
    )

status_text = ax.text(
    0.5,
    1.04,
    "",
    transform=ax.transAxes,
    ha="center",
    fontsize=10
)

# Planned safe routes
for index, smooth_path in enumerate(smooth_paths):
    ax.plot(
        smooth_path[:, 0],
        smooth_path[:, 1],
        linestyle="--",
        linewidth=1.2,
        color="#74C0FC",
        alpha=0.9,
        label="Safe planned route" if index == 0 else None,
        zorder=3
    )

# Actual car trajectory
driven_route_line, = ax.plot(
    [],
    [],
    color="#1864AB",
    linewidth=3,
    solid_capstyle="round",
    label="Actual car path",
    zorder=6
)

# Car body
car_body = Rectangle(
    (-CAR_LENGTH / 2, -CAR_WIDTH / 2),
    CAR_LENGTH,
    CAR_WIDTH,
    facecolor="#1971C2",
    edgecolor="black",
    linewidth=1.1,
    zorder=9
)

ax.add_patch(car_body)

# Windshield
windshield = Rectangle(
    (CAR_LENGTH * 0.10, -CAR_WIDTH * 0.36),
    CAR_LENGTH * 0.25,
    CAR_WIDTH * 0.72,
    facecolor="#D0EBFF",
    edgecolor="none",
    zorder=10
)

ax.add_patch(windshield)

car_label = ax.text(
    start[1],
    start[0] + 0.70,
    "CAR",
    ha="center",
    va="center",
    fontsize=7,
    fontweight="bold",
    color="#0B2E59",
    zorder=11
)

ax.legend(loc="upper left")


# ============================================================
# ANIMATION
# ============================================================

SEARCH_CELLS_PER_FRAME = 8
CAR_STATES_PER_FRAME = 4

search_frames = math.ceil(
    len(unique_visited_cells) / SEARCH_CELLS_PER_FRAME
)

drive_frames = math.ceil(
    len(car_states) / CAR_STATES_PER_FRAME
)

total_frames = search_frames + drive_frames + 25


def update_car_visualization(state_index):
    """Move and rotate the car object."""
    x, y, yaw, _ = car_states[state_index]

    transform = (
        Affine2D()
        .rotate_deg(math.degrees(yaw))
        .translate(x, y)
        + ax.transData
    )

    car_body.set_transform(transform)
    windshield.set_transform(transform)

    car_label.set_position((x, y + 0.70))


def update(frame):
    """Update one animation frame."""
    global display_map

    if frame == 0:
        display_map = parking_map.copy()

        for label, position in route_stops:
            if label == "A":
                display_map[position] = 4
            else:
                display_map[position] = 5

    # A* map search animation
    if frame < search_frames:
        end_index = min(
            (frame + 1) * SEARCH_CELLS_PER_FRAME,
            len(unique_visited_cells)
        )

        stop_positions = [
            position
            for _, position in route_stops
        ]

        for row, col in unique_visited_cells[:end_index]:
            if (row, col) not in stop_positions:
                display_map[row, col] = 2

        update_car_visualization(0)

        status_text.set_text(
            f"A* planning safe route: "
            f"{end_index}/{len(unique_visited_cells)} cells explored"
        )

    # Car driving animation
    elif frame < search_frames + drive_frames:
        drive_frame = frame - search_frames

        state_index = min(
            (drive_frame + 1) * CAR_STATES_PER_FRAME - 1,
            len(car_states) - 1
        )

        driven_x = [
            state[0]
            for state in car_states[:state_index + 1]
        ]

        driven_y = [
            state[1]
            for state in car_states[:state_index + 1]
        ]

        driven_route_line.set_data(driven_x, driven_y)

        update_car_visualization(state_index)

        current_destination = state_targets[state_index]

        status_text.set_text(
            f"Collision-safe navigation: driving to {current_destination}"
        )

    # Completed route
    else:
        driven_x = [state[0] for state in car_states]
        driven_y = [state[1] for state in car_states]

        driven_route_line.set_data(driven_x, driven_y)

        update_car_visualization(len(car_states) - 1)

        status_text.set_text(
            "Route complete — car safely visited C, D, E, and B"
        )

    for label, position in route_stops:
        if label == "A":
            display_map[position] = 4
        else:
            display_map[position] = 5

    image.set_data(display_map)

    return (
        image,
        driven_route_line,
        car_body,
        windshield,
        car_label,
        status_text
    )


animation = FuncAnimation(
    fig,
    update,
    frames=total_frames,
    interval=50,
    repeat=False,
    blit=False
)

plt.tight_layout()
plt.show()
