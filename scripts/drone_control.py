import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw
from mavsdk.offboard import OffboardError
from mavsdk.telemetry import LandedState
from map import DroneMap

SPAWN_X = -118.0
SPAWN_Y = -118.0

# take coordinates and calculate NED to use for movement
def calculate_ned_displacement(x, y):
    north = y - SPAWN_Y
    east = x - SPAWN_X

    return north, east
    
def convert_ned_to_coordinates(north, east):
    x = east + SPAWN_X
    y = north + SPAWN_Y

    return x, y

async def get_cell(drone, drone_map):
    async for telemetry in drone.telemetry.position_velocity_ned():
        position = telemetry.position
        x, y = convert_ned_to_coordinates(position.north_m, position.east_m)

        return drone_map.convert_coordinates_to_cell(x, y)

async def move_drone(drone, drone_map, north, east, down, tolerance=0.5):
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

        row, col = drone_map.convert_coordinates_to_cell(x, y)

        # update visitation map
        drone_map.mark_visited(row, col)

        distance = math.sqrt(dx * dx + dy * dy + dz * dz)

        if distance < tolerance:
            break

async def go_to_cell(drone, drone_map, row, col, alt, tolerance=0.5):
    x, y = drone_map.convert_cell_to_coordinates(row, col)

    north, east = calculate_ned_displacement(x, y)

    await move_drone(drone, drone_map, north, east, -alt, tolerance)

async def follow_astar_path(drone, drone_map, path, alt):
    for i, (row, col) in enumerate(path):

        if i == len(path) - 1:
            tolerance = 0.5
        else:
            tolerance = 2.0

        await go_to_cell(drone, drone_map, row, col, alt, tolerance)
        print(f"Reached cell ({row}, {col})")

def print_visitation_map(drone_map):
    for row in reversed(range(drone_map.rows)):
        for col in range(drone_map.columns):
            if drone_map.terrain_map[row, col] == 1:
                print("X", end=" ")
            elif drone_map.is_visited(row, col):
                print("1", end=" ")
            else:
                print("0", end=" ")
        print()

async def run():
    #connecting
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print(f"Drone connected")
            break

    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("Health OK")
            break


    drone_map = DroneMap(30, 30)
    drone_map.set_map("config/simulation.json")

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

    start = await get_cell(drone, drone_map)
    end = (20, 6)

    print("Current cell:", start)
    path = drone_map.a_star(start, end)

    if path is not None:
        print("Path:", path)
        await follow_astar_path(drone, drone_map, path, 5.0)
        print_visitation_map(drone_map)
    else:
        print("Pathfinding failed")

    await drone.offboard.stop()
    await drone.action.land()


# "main"
asyncio.run(run())