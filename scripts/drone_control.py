import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw
from mavsdk.offboard import OffboardError
from mavsdk.telemetry import LandedState
import sys
import socket
import json
import threading
import time

from map import DroneMap
from search_policy import DecentralizedSearchPolicy
from search_policy import TargetProximityDetector


DRONE_ID = int(sys.argv[1])

# same formula used in spawn script
SPAWN_X = -118.0 + (DRONE_ID % 2) * 5
SPAWN_Y = -118.0 + (DRONE_ID // 2) * 5

UDP_PORT = 14540 + DRONE_ID
BUS_SOCK = ("127.0.0.1", 15000)

drone_position = (SPAWN_X, SPAWN_Y, 0.6)
drone_position_lock = threading.Lock()
drone_map_lock = threading.Lock()

peer_positions = {}
peer_positions_lock = threading.Lock()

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
async def move_drone(drone, drone_map, detector, north, east, down, tolerance=0.5):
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
            drone_map.mark_visited(row, col, str(DRONE_ID))

            for target_id in detector.detect(x, y):
                new_finding = drone_map.record_target_finding(
                    target_id, x, y, str(DRONE_ID)
                )

                if new_finding:
                    print(f"Drone {DRONE_ID} found {target_id}")

        distance = math.sqrt(dx * dx + dy * dy + dz * dz)

        if distance < tolerance:
            break

# go to cell represented by (row, col)
async def go_to_cell(drone, drone_map, detector, row, col, alt, tolerance=0.5):
    x, y = drone_map.convert_cell_to_coordinates(row, col)

    north, east = calculate_ned_displacement(x, y)

    await move_drone(drone, drone_map, detector, north, east, -alt, tolerance)

# use a* to follow a path of cells
async def follow_astar_path(drone, drone_map, detector, path, alt, targets_found):
    for i, (row, col) in enumerate(path):
        if targets_found.is_set():
            return

        if i == len(path) - 1:
            tolerance = 0.5
        else:
            tolerance = 2.0

        await go_to_cell(drone, drone_map, detector, row, col, alt, tolerance)
        #print(f"Drone {DRONE_ID} reached cell ({row}, {col})")

# use a* to navigate to dest
async def astar_to_destination(drone, drone_map, detector, dest, alt, targets_found):
    start = await get_cell(drone, drone_map)

    print(f"Drone {DRONE_ID} current cell:", start)
    path = drone_map.a_star(start, dest)

    if path is not None:
        print(f"Drone {DRONE_ID} Path:", path)
        await follow_astar_path(drone, drone_map, detector, path, alt, targets_found)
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
def recv_msg(sock, stop_event, targets_found, drone_map):
    while not stop_event.is_set():
        try:
            data, addr = sock.recvfrom(65535)
            message = json.loads(data.decode())

            if message.get("message_type") == "finished":
                targets_found.set()
                break

            sender = message["sender"]
            payload = message["payload"]
            
            with drone_map_lock:
                changed = drone_map.merge_update(payload)
                
                if changed > 0:
                    print(f"Drone {DRONE_ID} received {changed} new data from Drone {sender}")

            with peer_positions_lock:
                peer_positions[sender] = payload["position"]

            #print(f"Drone {DRONE_ID} received: {payload['visited']}")
        except socket.timeout:
            pass

def send_bus_data(sock, drone_map, x, y, z):
    with drone_map_lock:
        map_data = drone_map.export_update(str(DRONE_ID))

    map_data["position"] = [x, y, z]

    msg = {
        "drone_id": str(DRONE_ID),
        "position": [x, y, z],
        "map_data": map_data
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

    with open("config/simulation.json", "r") as f:
        config = json.load(f)

    search_policy = DecentralizedSearchPolicy(str(DRONE_ID), config)
    drone_map = search_policy.map
    detector = TargetProximityDetector(config)

    stop_event = threading.Event()
    targets_found = threading.Event()

    send_thread = threading.Thread(target = send_msg, args = (sock, stop_event, drone_map), daemon = True)
    rcv_thread = threading.Thread(target = recv_msg, args = (sock, stop_event, targets_found, drone_map), daemon = True)

    send_thread.start()
    rcv_thread.start()

    start_time = time.monotonic()

    #setup for takefof
    await drone.action.set_takeoff_altitude(10.0)
    await drone.action.arm()

    #flight
    await drone.action.takeoff()

    #fly up until ___ meters
    async for position in drone.telemetry.position():
        if position.relative_altitude_m >= 9.5:
            break

    async for telemetry in drone.telemetry.position_velocity_ned():
        start_pos = telemetry.position
        break

    await drone.offboard.set_position_ned(PositionNedYaw(start_pos.north_m, start_pos.east_m, start_pos.down_m, 0.0))
    await drone.offboard.start()

    #testing here
    # Move drones away from each other
    while not targets_found.is_set():
        current_cell = await get_cell(drone, drone_map)

        with peer_positions_lock:
            peers = peer_positions.copy()
        with drone_map_lock:
            dest = search_policy.choose_next_goal(current_cell, peers)

        if dest is None:
            print(f"Drone {DRONE_ID} done searching")
            break

        print(f"Drone {DRONE_ID} goal: {dest}")

        success = await astar_to_destination(drone, drone_map, detector, dest, 10.0, targets_found)
        if not success:
            break

    time_elapsed = time.monotonic() - start_time
    if targets_found.is_set():
        print(f"Drone {DRONE_ID}: Completion time: {time_elapsed:.2f} seconds")
    else:
        print(f"Drone {DRONE_ID}: Search ended without finding all targets")

    await asyncio.sleep(1)

    await drone.offboard.stop()
    await drone.action.land()

    stop_event.set()
    send_thread.join()
    rcv_thread.join()

    sock.close()


# "main"
asyncio.run(run())