import tkinter as tk, heapq, random, time

grid_size = 70
canvas_size = 1000
block_size = canvas_size // grid_size

grid = [[{"state": 0, "visited": False} for _ in range(grid_size)] for _ in range(grid_size)]

root = tk.Tk()
root.title("Interactive Maze Solver")

canvas = tk.Canvas(root, width=canvas_size, height=canvas_size)
canvas.pack()

rectangles = [[None] * grid_size for _ in range(grid_size)]
paint_value = None
blue_block = None
green_block = None

last_head = [None]

#maze head
grid[0][0] = {"state": 3, "visited": True}

#speed
is_paused = False
visual_speed = 50

#map for colors
def get_color(value):
    return {
        0: "black", #Empty
        1: "forestgreen", #Wall
        2: "blue",  #End
        3: "red",   #Head of solver
        4: "darkgrey",  #Visited
        5: "red",  #Visit Next
        6: "blue" #Final Path
    }[value]


#Draw the grid and store rectangle references
def draw_grid():
    for i in range(grid_size):
        for j in range(grid_size):
            color = get_color(grid[i][j]["state"])
            x0 = j * block_size
            y0 = i * block_size
            x1 = x0 + block_size
            y1 = y0 + block_size
            rect = canvas.create_rectangle(x0, y0, x1, y1, fill=color, outline="gray")
            rectangles[i][j] = rect


#Set block to a specific value
def set_block(row, col, value):
    if 0 <= row < grid_size and 0 <= col < grid_size:
        grid[row][col]["state"] = value
        grid[row][col]["visited"] = False
        canvas.itemconfig(rectangles[row][col], fill=get_color(value))


#left click toggles between black and white
def on_press(event):
    global paint_value
    col = event.x // block_size
    row = event.y // block_size
    if 0 <= row < grid_size and 0 <= col < grid_size:
        state = grid[row][col]["state"]
        if grid[row][col]["state"] in (0, 1):
            paint_value = 1 - state
            set_block(row, col, paint_value)


#Drag to paint in the current color (ignores special blocks)
def on_drag(event):
    col = event.x // block_size
    row = event.y // block_size
    if 0 <= row < grid_size and 0 <= col < grid_size:
        state = grid[row][col]["state"]
        if state in (0, 1):
            set_block(row, col, paint_value)


#right click toggles the blue block
def on_right_click(event):
    global blue_block
    col = event.x // block_size
    row = event.y // block_size
    if 0 <= row < grid_size and 0 <= col < grid_size:
        if blue_block and (row, col) == blue_block:
            set_block(row, col, 0)
            grid[row][col]["visited"] = False
            blue_block = None
            return

        #ignore red block
        if grid[row][col] == 3:
            return

        #remove old blue block if exists
        if blue_block:
            old_r, old_c = blue_block
            if grid[old_r][old_c]["state"] == 2:
                set_block(old_r, old_c, 0)

        # Place new blue block
        set_block(row, col, 2)
        blue_block = (row, col)

def clear_grid():
    """Reset grid to all black, keep the red block."""
    global blue_block, green_block
    blue_block = None
    green_block = None
    for i in range(grid_size):
        for j in range(grid_size):
            if grid[i][j]["state"] != 3:  # Keep red
                grid[i][j] = {"state": 0, "visited": False}
                canvas.itemconfig(rectangles[i][j], fill="black")


def solve_button():
    global blue_block
    if blue_block is None:
        print("No goal set!")
        return

    start = (0, 0)
    goal = blue_block
    visualize_a_star(start, goal)


def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])  # Manhattan distance


def reconstruct_path(came_from, current):
    total_path = [current]
    while current in came_from:
        current = came_from[current]
        total_path.append(current)
    return total_path[::-1]


def get_neighbors(node, grid, grid_size):
    x, y = node
    directions = [(1, 0), (-1, 0), (0, 1), (0, -1)]
    for dx, dy in directions:
        nx, ny = x + dx, y + dy
        if 0 <= nx < grid_size and 0 <= ny < grid_size:
            # Only walkable (state 0 or 2 (goal))
            if grid[nx][ny]["state"] in (0, 2):
                yield (nx, ny)


def a_star(grid, start, goal, grid_size):
    open_set = []
    heapq.heappush(open_set, (0, start))

    came_from = {}
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            return reconstruct_path(came_from, current)

        for neighbor in get_neighbors(current, grid, grid_size):
            tentative_g_score = g_score[current] + 1  # cost is 1 per step
            if tentative_g_score < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None


def visualize_a_star(start, goal):
    open_set = []
    heapq.heappush(open_set, (0, start))

    came_from = {}
    g_score = {start: 0}
    f_score = {start: heuristic(start, goal)}

    open_set_set = {start}
    closed_set = set()

    start_time = time.time()

    def step():
        if is_paused:
            root.after(visual_speed, step)
            return

        if not open_set:
            print("No path found")
            return

        _, current = heapq.heappop(open_set)
        open_set_set.discard(current)

        if current == goal:
            path = reconstruct_path(came_from, current)
            draw_path(path)
            end_time = time.time()
            print(f"Path found! Moves: {len(path) - 1}, Time: {round(end_time - start_time, 2)}s")
            return

        closed_set.add(current)
        x, y = current
        if grid[x][y]["state"] not in (2, 3):
            set_block(x, y, 4)  # Mark visited

        for neighbor in get_neighbors(current, grid, grid_size):
            if neighbor in closed_set:
                continue
            tentative_g_score = g_score[current] + 1

            if tentative_g_score < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + heuristic(neighbor, goal)

                if neighbor not in open_set_set:
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
                    open_set_set.add(neighbor)
                    nx, ny = neighbor
                    if grid[nx][ny]["state"] not in (2, 3):
                        set_block(nx, ny, 5)  # Mark frontier

        root.after(visual_speed, step)  # Respect global speed

    step()

def draw_path(path):
    for (x, y) in path:
        if grid[x][y]["state"] not in (2,3):  # Skip start and goal
            set_block(x, y, 6)


def generate_maze():
    # Reset grid to walls
    for i in range(grid_size):
        for j in range(grid_size):
            set_block(i, j, 1)  # All walls

    start = (0, 0)
    stack = [start]
    visited = {start}

    def carve():
        global is_paused

        if is_paused:
            root.after(visual_speed, carve)
            return

        if not stack:
            print("Maze generation complete!")
            return

        x, y = stack[-1]

        # Get neighbors 2 steps away
        neighbors = []
        for dx, dy in [(0, 2), (2, 0), (0, -2), (-2, 0)]:
            nx, ny = x + dx, y + dy
            if 0 <= nx < grid_size and 0 <= ny < grid_size and (nx, ny) not in visited:
                neighbors.append((nx, ny))

        if neighbors:
            nx, ny = random.choice(neighbors)
            visited.add((nx, ny))
            stack.append((nx, ny))

            # Carve the wall between current cell and new cell
            wall_x, wall_y = (x + nx) // 2, (y + ny) // 2
            set_block(wall_x, wall_y, 0)
            set_block(nx, ny, 0)

            # Leave the previous head as black (carved)
            set_block(x, y, 0)

            # Mark NEW head
            set_block(nx, ny, 3)  # 3 = head color

        else:
            # Backtracking: remove head from current
            set_block(x, y, 0)  # leave it black
            stack.pop()

            # If we still have a stack, color the new head
            if stack:
                hx, hy = stack[-1]
                set_block(hx, hy, 3)

        root.after(visual_speed, carve)

    carve()

def toggle_pause():
    global is_paused
    is_paused = not is_paused
    print("Paused" if is_paused else "Resumed")

def speed_up():
    global visual_speed
    visual_speed = max(5, visual_speed // 2)
    print("Speed:", visual_speed, "ms/step")

def slow_down():
    global visual_speed
    visual_speed = min(500, visual_speed * 2)
    print("Speed:", visual_speed, "ms/step")

# Bind events
canvas.bind("<Button-1>", on_press)
canvas.bind("<B1-Motion>", on_drag)
canvas.bind("<Button-3>", on_right_click)  # Blue block toggle

draw_grid()

# Buttons at the bottom
button_frame = tk.Frame(root)
button_frame.pack(pady=10)

clear_button = tk.Button(button_frame, text="Clear", command=clear_grid)
clear_button.pack(side=tk.LEFT, padx=5)

solve_button = tk.Button(button_frame, text="Solve", command=solve_button)
solve_button.pack(side=tk.LEFT, padx=5)

create_button = tk.Button(button_frame, text="Create", command=generate_maze)
create_button.pack(side=tk.LEFT, padx=5)

pause_button = tk.Button(button_frame, text="Pause/Resume", command=toggle_pause)
pause_button.pack(side=tk.LEFT, padx=5)

faster_button = tk.Button(button_frame, text="Faster", command=speed_up)
faster_button.pack(side=tk.LEFT, padx=5)

slower_button = tk.Button(button_frame, text="Slower", command=slow_down)
slower_button.pack(side=tk.LEFT, padx=5)

root.mainloop()