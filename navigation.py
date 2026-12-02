import tkinter as tk
from tkinter import ttk
from tkinter import messagebox, simpledialog
import heapq
import json
import os

# Define grid size and initialize
grid_size = 20
grid = [[0 for _ in range(grid_size)] for _ in range(grid_size)]

# Global variables
waypoints = {}
robot_arrow = None
current_position = None
start_orientation = "Up"
end_orientation = "Up"
start_position = None
orientation = "Up"
obstacles = set()
waypoints_file = "waypoints.json"
set_obstacle_mode = False

# Load saved waypoints if they exist
if os.path.exists(waypoints_file):
    with open(waypoints_file, "r") as file:
        waypoints = json.load(file)

# A* algorithm
def a_star(grid, start, target):
    rows, cols = len(grid), len(grid[0])
    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    g_score = {start: 0}
    f_score = {start: heuristic(start, target)}

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == target:
            return reconstruct_path(came_from, current)

        x, y = current
        for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            neighbor = (x + dx, y + dy)
            if 0 <= neighbor[0] < rows and 0 <= neighbor[1] < cols:
                if grid[neighbor[0]][neighbor[1]] == 1:  # Obstacle
                    continue

                tentative_g_score = g_score[current] + 1
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + heuristic(neighbor, target)
                    if neighbor not in [n[1] for n in open_set]:
                        heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None

def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def reconstruct_path(came_from, current):
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    return path[::-1]

# Dropdown for Orientation
def set_orientation_dropdown(title):
    global orientation

    orientation_window = tk.Toplevel(root)
    orientation_window.title(title)
    orientation_window.geometry("300x200")

    tk.Label(orientation_window, text="Select Orientation:").pack(pady=10)

    orientations = ["Up", "Right", "Down", "Left"]
    selected_orientation = tk.StringVar(value=orientation)

    dropdown = ttk.Combobox(orientation_window, textvariable=selected_orientation, values=orientations, state="readonly")
    dropdown.pack(pady=10)

    def confirm_orientation():
        global orientation
        orientation = selected_orientation.get()
        print(f"Orientation set to {orientation}")
        orientation_window.destroy()

    ttk.Button(orientation_window, text="Confirm", command=confirm_orientation).pack(pady=10)
    ttk.Button(orientation_window, text="Cancel", command=orientation_window.destroy).pack(pady=10)

# GUI Functions
def on_cell_click(event):
    global current_position, start_position, set_obstacle_mode, start_orientation

    col = event.x // cell_size
    row = event.y // cell_size

    if set_obstacle_mode:
        # Set an obstacle
        obstacles.add((row, col))
        grid[row][col] = 1
        draw_grid()
    else:
        # Set the robot's start position or a waypoint
        if current_position is None:
            current_position = (row, col)
            start_position = current_position
            grid[row][col] = 2
            set_orientation_dropdown("Set Starting Orientation")
            draw_grid()
            messagebox.showinfo("Robot Start", f"Robot starting position set at {current_position}")
        else:
            name = simpledialog.askstring("Waypoint Name", "Enter a name for this waypoint:")
            if name:
                waypoints[name] = (row, col)
                grid[row][col] = 3
                draw_grid()
                save_waypoints()
                messagebox.showinfo("Waypoint Saved", f"Waypoint '{name}' saved at {row, col}")

def toggle_obstacle_mode():
    global set_obstacle_mode
    set_obstacle_mode = not set_obstacle_mode
    mode_label.config(text="Mode: Obstacle" if set_obstacle_mode else "Mode: Waypoint")

def draw_grid():
    canvas.delete("all")
    for row in range(grid_size):
        for col in range(grid_size):
            x1 = col * cell_size
            y1 = row * cell_size
            x2 = x1 + cell_size
            y2 = y1 + cell_size

            if grid[row][col] == 1:  # Obstacle
                canvas.create_rectangle(x1, y1, x2, y2, fill="black")
            elif grid[row][col] == 2:  # Start
                canvas.create_rectangle(x1, y1, x2, y2, fill="green")
            elif grid[row][col] == 3:  # Waypoint
                canvas.create_rectangle(x1, y1, x2, y2, fill="blue")
            else:  # Empty cell
                canvas.create_rectangle(x1, y1, x2, y2, fill="white", outline="gray")

def go_back_to_start():
    global current_position, start_position
    if start_position is None or current_position is None:
        messagebox.showerror("Error", "Starting position is not set!")
        return

    path = a_star(grid, current_position, start_position)
    if path:
        animate_robot(path)
        current_position = start_position
        messagebox.showinfo("Path Completed", f"Returned to the starting position!")
    else:
        messagebox.showerror("Error", "No path found to return to the start!")

def open_waypoint_selection():
    if not waypoints:  # Check if waypoints exist
        messagebox.showinfo("No Waypoints", "No waypoints available. Please add waypoints first!")
        return

    waypoint_window = tk.Toplevel(root)
    waypoint_window.title("Select Waypoint")
    waypoint_window.geometry("400x400")

    def select_waypoint(waypoint_name):
        waypoint_window.destroy()
        execute_path(waypoint_name)

    for waypoint_name in waypoints.keys():
        ttk.Button(waypoint_window, text=waypoint_name, command=lambda wn=waypoint_name: select_waypoint(wn)).pack(
            pady=10, padx=10, fill=tk.X, ipady=5
        )
        
# Define the new functions for movement and rotation
def print_moving_forward(current):
    print(f"Moving forward to {current}")

def print_rotating_left():
    print("Rotating left")

def print_rotating_right():
    print("Rotating right")

def execute_path(waypoint_name=None):
    global current_position
    if waypoint_name is None:
        messagebox.showerror("Error", "Waypoint name must be provided!")
        return
    if current_position is None:
        messagebox.showerror("Error", "Set the robot's starting position first!")
        return
    if waypoint_name not in waypoints:
        messagebox.showerror("Error", f"Waypoint '{waypoint_name}' not found!")
        return

    target_position = waypoints[waypoint_name]
    path = a_star(grid, current_position, target_position)

    if path:
        animate_robot(path)
        current_position = target_position
        messagebox.showinfo("Path Found", f"Path to '{waypoint_name}' completed!")
    else:
        messagebox.showerror("Error", "No path found to the selected waypoint!")

# Updated animate_robot function to use the new functions
def animate_robot(path):
    global robot_arrow, orientation, current_position

    orientations = ["Up", "Right", "Down", "Left"]

    for i in range(1, len(path)):
        previous = path[i - 1]
        current = path[i]

        # Determine movement direction
        if current[0] < previous[0]:
            new_orientation = "Up"
        elif current[0] > previous[0]:
            new_orientation = "Down"
        elif current[1] < previous[1]:
            new_orientation = "Left"
        elif current[1] > previous[1]:
            new_orientation = "Right"

        # Determine rotation steps
        if new_orientation != orientation:
            current_index = orientations.index(orientation)
            target_index = orientations.index(new_orientation)
            steps = (target_index - current_index) % 4

            if steps == 1:  # 90-degree turn to the right
                print_rotating_right()
            elif steps == 3:  # 90-degree turn to the left
                print_rotating_left()
            elif steps == 2:  # 180-degree turn
                print_rotating_right()
                print_rotating_right()

            orientation = orientations[(current_index + steps) % 4]

        # Move forward
        print_moving_forward(current)

        x = current[1] * cell_size + cell_size // 2
        y = current[0] * cell_size + cell_size // 2
        if robot_arrow:
            canvas.delete(robot_arrow)
        robot_arrow = canvas.create_polygon(
            [(x, y - 15), (x - 10, y + 10), (x + 10, y + 10)] if orientation == "Up" else
            [(x, y + 15), (x - 10, y - 10), (x + 10, y - 10)] if orientation == "Down" else
            [(x - 15, y), (x + 10, y - 10), (x + 10, y + 10)] if orientation == "Left" else
            [(x + 15, y), (x - 10, y - 10), (x - 10, y + 10)],
            fill="red"
        )
        canvas.update()
        canvas.after(300)

    current_position = path[-1]

def save_waypoints():
    with open(waypoints_file, "w") as file:
        json.dump(waypoints, file)

def reset_grid():
    global grid, current_position, waypoints, robot_arrow, obstacles, start_position
    current_position = None
    start_position = None
    waypoints = {}
    obstacles = set()
    robot_arrow = None
    grid = [[0 for _ in range(grid_size)] for _ in range(grid_size)]
    save_waypoints()
    draw_grid()

def quit_application():
    print("Exiting application.")
    root.destroy()

# Initialize Tkinter
root = tk.Tk()
root.title("Waypoint Navigation with Obstacles")

# Layout: Buttons on the left, grid on the right
main_frame = ttk.Frame(root)
main_frame.pack(side=tk.LEFT, fill=tk.Y)

canvas = tk.Canvas(root, width=800, height=800, bg="white")
canvas.pack(side=tk.RIGHT, expand=True, fill=tk.BOTH)

# Define cell size
cell_size = canvas.winfo_reqwidth() // grid_size

# Bind mouse click
canvas.bind("<Button-1>", on_cell_click)

# Control Panel
mode_label = ttk.Label(main_frame, text="Mode: Waypoint")
mode_label.pack(pady=10)
ttk.Button(main_frame, text="Set Orientation", command=lambda: set_orientation_dropdown("Set Robot Orientation")).pack(pady=10, padx=10, fill=tk.X)
ttk.Button(main_frame, text="Go Back to Start", command=go_back_to_start).pack(pady=10, padx=10, fill=tk.X)
ttk.Button(main_frame, text="Toggle Obstacle Mode", command=toggle_obstacle_mode).pack(pady=10, padx=10, fill=tk.X)
ttk.Button(main_frame, text="Navigate to Waypoint", command=open_waypoint_selection).pack(pady=10, padx=10, fill=tk.X)
ttk.Button(main_frame, text="Reset Grid", command=reset_grid).pack(pady=10, padx=10, fill=tk.X)
ttk.Button(main_frame, text="Quit", command=quit_application).pack(pady=10, padx=10, fill=tk.X)

# Draw initial grid
draw_grid()

# Start Tkinter loop
root.mainloop()
