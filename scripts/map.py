import json
import numpy as np
import heapq 
import math

CARDINAL_COST = 70
DIAGONAL_COST = 99

class DroneMap:
    def __init__(self, rows, columns):
        self.rows = rows
        self.columns = columns
        self.terrain_map = np.zeros((rows, columns))
        self.visitation_map = np.zeros((rows, columns))
    
    # initialize visitation and terrain map
    def set_map(self, json_file):
        with open(json_file, "r") as f:
            contents = json.load(f)

        grid = contents["grid"]

        self.rows = grid["rows"]
        self.columns = grid["cols"]
        self.cell_size = grid["cell_size_m"]
        self.origin_x = grid["origin_x_m"]
        self.origin_y = grid["origin_y_m"]

        self.terrain_map = np.zeros((self.rows, self.columns))
        self.visitation_map = np.zeros((self.rows, self.columns))

        for obstacle in contents["obstacle_cells"]:
            row = obstacle["row"]
            col = obstacle["col"]

            self.terrain_map[row][col] = 1

    # take map and convert the cell to coordinates in gazebo world
    def convert_cell_to_coordinates(self, row, col):
        # take origin (corner) and add col/row * cell_size to get coordinates to go to
        # 0.5 is added to col/row in order to navigate to center of cell
        x = self.origin_x + (col + 0.5) * self.cell_size
        y = self.origin_y + (row + 0.5) * self.cell_size

        return x, y

    # take coordinates and convert to cell
    def convert_coordinates_to_cell(self, x, y):
        # take coordinate and subtract origin coordinate from it to calculate distance away from origin
        # then divide by cell size to get the row, use floor to round
        col = math.floor((x - self.origin_x) / self.cell_size)
        row = math.floor((y - self.origin_y) / self.cell_size)

        return row, col

    # checks if cell is available to visit
    def visitable_cell(self, row, col):
        # out of bounds
        if (row < 0 or row >= self.rows) or (col < 0 or col >= self.columns):
            return False

        # obstacle
        if self.terrain_map[row, col] == 1:
            return False

        return True

    # gives a list of neighboring cells that drone can move to
    # used for a*
    def get_valid_neighbors(self, row, col):
        directions = [
            (1, -1), (1, 0), (1, 1),
            (0, -1), (0, 1),
            (-1, -1), (-1, 0), (-1, 1)
        ]

        neighbors = []

        for row_val, col_val in directions:
            new_row = row + row_val
            new_col = col + col_val

            if self.visitable_cell(new_row, new_col):
                if row_val != 0 and col_val != 0:
                    cost = DIAGONAL_COST
                else:
                    cost = CARDINAL_COST

                neighbors.append(((new_row, new_col), cost))

        return neighbors

    # returns value of heuristic for a*
    def heuristic(self, start, end):
        row_diff = abs(start[0] - end[0])
        col_diff = abs(start[1] - end[1])

        diagonal_cost = DIAGONAL_COST - CARDINAL_COST

        # whichever direction has less moves is the one we move diagonally for
        # ex. if 2 rows away and 5 columns away, row movement can be done through diagonal movement
        #   so that column movement can be done simultaneously
        if row_diff > col_diff:
            return CARDINAL_COST * row_diff + diagonal_cost * col_diff
        else:
            return CARDINAL_COST * col_diff + diagonal_cost * row_diff

    #takes in 2 tuples representing coordinates
    #use octile distance formula (8 way grid movement) for heuristic
    def a_star(self, start_coords, end_coords):
        open_list = []                  # stores discovered unexplored nodes
        closed_set = set()              # stores explored nodes
        node_predecessors = {}          # dict of (coord: coord with cheapest path)
        g_score = {start_coords: 0}     # dict of (coords: cost from start to coords)

        h = self.heuristic(start_coords, end_coords)
        heapq.heappush(open_list, (h, 0, start_coords))

        while len(open_list) > 0:
            # choose coords with smallest f-value (estimated path cost)
            _, _, curr = heapq.heappop(open_list)

            # skip cell if already explored
            if curr in closed_set:
                continue
            # if cell is end goal, reconstruct path
            if curr == end_coords:
                path = [curr]

                while curr in node_predecessors:
                    curr = node_predecessors[curr]
                    path.append(curr)

                path.reverse()
                return path

            # cell is now considered explored
            closed_set.add(curr)

            # iterate through neighbor cells
            for neighbor, cost in self.get_valid_neighbors(curr[0], curr[1]):
                if neighbor in closed_set:
                    continue
                
                # get cost to travel to neighbor from start
                tentative_g = g_score[curr] + cost

                # if new path to neighbor cell is cheaper than existing one, update variables
                if tentative_g < g_score.get(neighbor, float("inf")):
                    node_predecessors[neighbor] = curr      # current node becomes predecessor of neighbor
                    g_score[neighbor] = tentative_g         # path cost updated

                    h = self.heuristic(neighbor, end_coords)
                    f = tentative_g + h

                    # add neighbor to unexplored cells priority queue based on f-value
                    # negative g-value prioritize larger g-values when f-values equal
                    heapq.heappush(open_list, (f, -tentative_g, neighbor))

        return 
        
    # check if cell is visited
    def is_visited(self, row, col):
        return self.visitation_map[row, col] == 1

    # mark cell as visited on visitation map
    def mark_visited(self, row, col):
        if self.visitable_cell(row, col):
            self.visitation_map[row, col] = 1

    # dfor communicating
    def get_visited_cells(self):
        visited_cells = []

        for row in range(self.rows):
            for col in range(self.columns):
                if self.is_visited(row, col):
                    visited_cells.append([row, col])

        return visited_cells

    # merge visitation_map in arguments with own
    def merge_visitation_map(self, visited_cells):
        for row, col in visited_cells:
            if self.visitable_cell(row, col):
                self.visitation_map[row, col] = 1



# if __name__ == "__main__":
#     drone_map = DroneMap(30, 30)
#     drone_map.set_map("config/simulation.json")

#     path = drone_map.a_star((14, 5), (14, 9))
#     print(path)