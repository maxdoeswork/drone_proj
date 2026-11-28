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

async def move_drone(drone, north, east, down):
    await drone.offboard.set_position_ned(PositionNedYaw(north, east, down, 0.0))

    async for telemetry in drone.telemetry.position_velocity_ned():
        position = telemetry.position
        dx = position.north_m - north
        dy = position.east_m - east
        dz = position.down_m - down

        distance = math.sqrt(dx * dx + dy * dy + dz * dz)

        if(distance < 0.5):
            break

async def go_to_cell(drone, drone_map, row, col, alt):
    x, y = drone_map.grid_to_world(row, col)

    north, east = calculate_ned_displacement(x, y)

    await move_drone(drone, north, east, -altitude) 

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
    await move_drone(drone, start_pos.north_m + 10, start_pos.east_m, start_pos.down_m)
    await move_drone(drone, start_pos.north_m + 10, start_pos.east_m + 10, start_pos.down_m)
    await move_drone(drone, start_pos.north_m , start_pos.east_m + 10, start_pos.down_m)
    await move_drone(drone, start_pos.north_m, start_pos.east_m, start_pos.down_m)

    await drone.offboard.stop()
    await drone.action.land()


# "main"
asyncio.run(run())