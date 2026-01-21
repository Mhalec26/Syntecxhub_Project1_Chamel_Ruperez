from pyamaze import maze, agent, textLabel
from queue import PriorityQueue


def heuristic(pos_a, pos_b):
    r1, c1 = pos_a
    r2, c2 = pos_b
    return abs(r1 - r2) + abs(c1 - c2)


def astar_search(maze_obj):
    start_cell = (maze_obj.rows, maze_obj.cols)
    goal_cell = (1, 1)

    g_cost = {cell: float('inf') for cell in maze_obj.grid}
    f_cost = {cell: float('inf') for cell in maze_obj.grid}

    g_cost[start_cell] = 0
    f_cost[start_cell] = heuristic(start_cell, goal_cell)

    frontier = PriorityQueue()
    frontier.put((f_cost[start_cell], start_cell))

    came_from = {}

    while not frontier.empty():
        current = frontier.get()[1]

        if current == goal_cell:
            break

        for direction in 'ESNW':
            if maze_obj.maze_map[current][direction]:
                r, c = current

                if direction == 'E':
                    neighbor = (r, c + 1)
                elif direction == 'W':
                    neighbor = (r, c - 1)
                elif direction == 'N':
                    neighbor = (r - 1, c)
                else:  # 'S'
                    neighbor = (r + 1, c)

                tentative_g = g_cost[current] + 1
                tentative_f = tentative_g + heuristic(neighbor, goal_cell)

                if tentative_f < f_cost[neighbor]:
                    g_cost[neighbor] = tentative_g
                    f_cost[neighbor] = tentative_f
                    frontier.put((tentative_f, neighbor))
                    came_from[neighbor] = current

    path = {}
    cell = goal_cell
    while cell != start_cell:
        path[came_from[cell]] = cell
        cell = came_from[cell]

    return path


if __name__ == "__main__":
    m = maze(8, 7)
    m.CreateMaze()

    solution_path = astar_search(m)

    explorer = agent(m, footprints=True)
    m.tracePath({explorer: solution_path})

    textLabel(m, "A* Path Length", len(solution_path) + 1)

    m.run()
