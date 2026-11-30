import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw
from mavsdk.offboard import OffboardError
from mavsdk.telemetry import LandedState
from map import DroneMap
import sys
import socket
import json
import threading
import time


DRONE_ID = int(sys.argv[1])

# same formula used in spawn script
SPAWN_X = -118.0 + (DRONE_ID % 2) * 5
SPAWN_Y = -118.0 + (DRONE_ID // 2) * 5

UDP_PORT = 14540 + DRONE_ID
BUS_SOCK = ("127.0.0.1", 15000)

drone_position = (SPAWN_X, SPAWN_Y, 0.6)
drone_position_lock = threading.Lock()
drone_map_lock = threading.Lock()

# take coordinates and calculate NED to use for movement
def calculate_ned_displacement(x, y):
    north = y - SPAWN_Y
    east = x - SPAWN_X

    return north, east

# take NED and convert to coordinates
# used to get drone's current cell and to update visitation map cells
def convert_ned_to_coordinates(north, east):
    x = east + SPAWN_X
    y = north + SPAWN_Y

    return x, y

# get cell that drone is currently located in
async def get_cell(drone, drone_map):
    async for telemetry in drone.telemetry.position_velocity_ned():
        position = telemetry.position
        x, y = convert_ned_to_coordinates(position.north_m, position.east_m)

        return drone_map.convert_coordinates_to_cell(x, y)

# move drone using NED coordinates
async def move_drone(drone, drone_map, north, east, down, tolerance=0.5):
    global drone_position

    await drone.offboard.set_position_ned(PositionNedYaw(north, east, down, 0.0))

    async for telemetry in drone.telemetry.position_velocity_ned():
        position = telemetry.position
        dx = position.north_m - north
        dy = position.east_m - east
        dz = position.down_m - down

        x, y = convert_ned_to_coordinates(
            position.north_m,
            position.east_m
        )

        # set current_position var for communication
        z = 0.6 - position.down_m
        with drone_position_lock:
            drone_position = (x, y, z)

        row, col = drone_map.convert_coordinates_to_cell(x, y)

        # update visitation map
        with drone_map_lock:
            drone_map.mark_visited(row, col)

        distance = math.sqrt(dx * dx + dy * dy + dz * dz)

        if distance < tolerance:
            break

# go to cell represented by (row, col)
async def go_to_cell(drone, drone_map, row, col, alt, tolerance=0.5):
    x, y = drone_map.convert_cell_to_coordinates(row, col)

    north, east = calculate_ned_displacement(x, y)

    await move_drone(drone, drone_map, north, east, -alt, tolerance)

# use a* to follow a path of cells
async def follow_astar_path(drone, drone_map, path, alt):
    for i, (row, col) in enumerate(path):

        if i == len(path) - 1:
            tolerance = 0.5
        else:
            tolerance = 2.0

        await go_to_cell(drone, drone_map, row, col, alt, tolerance)
        print(f"Drone {DRONE_ID} reached cell ({row}, {col})")

# use a* to navigate to dest
async def astar_to_destination(drone, drone_map, dest, alt):
    start = await get_cell(drone, drone_map)

    print(f"Drone {DRONE_ID} current cell:", start)
    path = drone_map.a_star(start, dest)

    if path is not None:
        print(f"Drone {DRONE_ID} Path:", path)
        await follow_astar_path(drone, drone_map, path, alt)
        print_visitation_map(drone_map)
    else:
        print(f"Drone {DRONE_ID} pathfinding failed")
        return False

    return True

# print out visitation_map
def print_visitation_map(drone_map):
    print(f"Drone {DRONE_ID} Visitation Map:\n")
    print("X = Obstacle\n")
    print("1 = Visited\n")
    print("- = Not Visited\n")
    for row in reversed(range(drone_map.rows)):
        for col in range(drone_map.columns):
            if drone_map.terrain_map[row, col] == 1:
                print("X", end=" ")
            elif drone_map.is_visited(row, col):
                print("1", end=" ")
            else:
                print("-", end=" ")
        print()

# the following is for p2p communication
def recv_msg(sock, stop_event, drone_map):
    while not stop_event.is_set():
        try:
            data, addr = sock.recvfrom(65535)
            message = json.loads(data.decode())

            visited_cells = message["payload"]["visited_cells"]
            with drone_map_lock:
                drone_map.merge_visitation_map(visited_cells)

            print(f"Drone {DRONE_ID} received: {message["payload"]["visited_cells"]}")
        except socket.timeout:
            pass

def send_bus_data(sock, drone_map, x, y, z):
    visited_cells = []
    with drone_map_lock:
        visited_cells = drone_map.get_visited_cells()

    msg = {
        "drone_id": str(DRONE_ID),
        "position": [x, y, z],
        "map_data": {
            "visited_cells": visited_cells
        }
    }

    sock.sendto(json.dumps(msg).encode(), BUS_SOCK)

def send_msg(sock, stop_event, drone_map):
    while not stop_event.is_set():
        with drone_position_lock:
            x, y, z = drone_position
        send_bus_data(sock, drone_map, x, y, z)
        time.sleep(0.25)


async def run():
    # create socket for communicating
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(0.1)

    # connecting
    drone = System(port=50051 + DRONE_ID)
    udp_address = f"udpin://0.0.0.0:{UDP_PORT}"
    await drone.connect(system_address = udp_address)

    async for state in drone.core.connection_state():
        if state.is_connected:
            print(f"Drone {DRONE_ID} connected")
            break

    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print(f"Drone {DRONE_ID} Health OK")
            break

    drone_map = DroneMap(30, 30)
    drone_map.set_map("config/simulation.json")

    stop_event = threading.Event()

    send_thread = threading.Thread(target = send_msg,args = (sock, stop_event, drone_map), daemon = True)
    rcv_thread = threading.Thread(target = recv_msg,args = (sock, stop_event, drone_map), daemon = True)

    send_thread.start()
    rcv_thread.start()

    #setup for takefof
    await drone.action.set_takeoff_altitude(5.0)
    await drone.action.arm()

    #flight
    await drone.action.takeoff()

    #fly up until ___ meters
    async for position in drone.telemetry.position():
        if position.relative_altitude_m >= 4.5:
            break

    async for telemetry in drone.telemetry.position_velocity_ned():
        start_pos = telemetry.position
        break

    await drone.offboard.set_position_ned(PositionNedYaw(start_pos.north_m, start_pos.east_m, start_pos.down_m, 0.0))
    await drone.offboard.start()

    #testing here
    dest = (3, 8)
    if DRONE_ID == 0:
        dest = (8, 3)
    await astar_to_destination(drone, drone_map, dest, 5.0)
    
    dest = (8, 8)
    await astar_to_destination(drone, drone_map, dest, 5.0)

    dest = (11, 8)
    if DRONE_ID == 0:
        dest = (8, 11)
    await astar_to_destination(drone, drone_map, dest, 5.0)

    await drone.offboard.stop()
    await drone.action.land()

    stop_event.set()
    send_thread.join()
    rcv_thread.join()

    sock.close()


# "main"
asyncio.run(run())