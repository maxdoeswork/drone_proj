import json
import numpy as np
import heapq 
import math

class DroneMap:
    def __init__(self, rows, columns):
        self.rows = rows
        self.columns = columns
        self.terrain_map = np.zeros((rows, columns))
        self.visitation_map = np.zeros((rows, columns))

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

        for obstacle in config["obstacle_cells"]:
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

    #takes in 2 tuples representing coordinates
    #use octile distance formula (8 way grid movement) for heuristic
    def a_star(self, start_coords, end_coords):
        return -1