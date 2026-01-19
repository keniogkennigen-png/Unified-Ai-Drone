"""
OmniDrone-AI Command Line Interface
====================================

Simple CLI for basic drone operations and testing.
"""

import asyncio
import sys
import argparse
import logging
from typing import Optional

from .core.drone_manager import DroneManager
from .core.state import FlightMode

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


def create_parser() -> argparse.ArgumentParser:
    """Create argument parser."""
    parser = argparse.ArgumentParser(
        description="OmniDrone-AI CLI",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  connect px4:
    python -m omnidrone_ai.cli connect --firmware px4 --connection udp://127.0.0.1:14550
    
  arm and takeoff:
    python -m omnidrone_ai.cli arm --firmware px4 --connection udp://127.0.0.1:14550 --altitude 5
    
  execute mission:
    python -m omnidrone_ai.cli mission --firmware px4 --connection udp://127.0.0.1:14550 --waypoints "[{'lat': 37.7749, 'lon': -122.4194, 'alt': 10}]"
        """
    )
    
    subparsers = parser.add_subparsers(dest="command", help="Available commands")
    
    # Connect command
    connect_parser = subparsers.add_parser("connect", help="Connect to drone")
    connect_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    connect_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    connect_parser.add_argument("--timeout", "-t", type=float, default=30.0, help="Connection timeout")
    
    # Arm command
    arm_parser = subparsers.add_parser("arm", help="Arm motors")
    arm_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    arm_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    arm_parser.add_argument("--altitude", "-a", type=float, default=5.0, help="Takeoff altitude")
    
    # Disarm command
    disarm_parser = subparsers.add_parser("disarm", help="Disarm motors")
    disarm_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    disarm_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    
    # Takeoff command
    takeoff_parser = subparsers.add_parser("takeoff", help="Takeoff")
    takeoff_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    takeoff_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    takeoff_parser.add_argument("--altitude", "-a", type=float, default=5.0, help="Takeoff altitude")
    
    # Land command
    land_parser = subparsers.add_parser("land", help="Land")
    land_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    land_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    
    # RTL command
    rtl_parser = subparsers.add_parser("rtl", help="Return to launch")
    rtl_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    rtl_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    
    # Status command
    status_parser = subparsers.add_parser("status", help="Get drone status")
    status_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    status_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    status_parser.add_argument("--watch", "-w", action="store_true", help="Watch status continuously")
    
    # Mission command
    mission_parser = subparsers.add_parser("mission", help="Execute mission")
    mission_parser.add_argument("--firmware", "-f", default="px4", help="Firmware type")
    mission_parser.add_argument("--connection", "-c", required=True, help="Connection string")
    mission_parser.add_argument("--waypoints", "-w", required=True, help="Waypoints as JSON")
    
    return parser


async def run_connect(args):
    """Run connect command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if await drone.connect(args.connection, args.firmware, args.timeout):
        print(f"Connected to {args.firmware}")
        
        # Subscribe to state updates
        def on_state(state):
            print(f"Position: N={state.position.x:.1f}, E={state.position.y:.1f}, D={state.position.z:.1f}")
            print(f"Battery: {state.battery.remaining_percent}%")
        
        drone.subscribe('state_update', on_state)
        
        # Keep running
        while drone.is_connected():
            await asyncio.sleep(1)
    else:
        print("Failed to connect")
        sys.exit(1)


async def run_arm(args):
    """Run arm command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    if await drone.arm():
        print("Motors armed")
        
        # Auto takeoff if altitude specified
        if args.altitude > 0:
            await asyncio.sleep(1)
            if await drone.takeoff(args.altitude):
                print(f"Takeoff to {args.altitude}m initiated")
    else:
        print("Arming failed")
        sys.exit(1)
    
    await drone.disconnect()


async def run_disarm(args):
    """Run disarm command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    if await drone.disarm():
        print("Motors disarmed")
    else:
        print("Disarming failed")
        sys.exit(1)
    
    await drone.disconnect()


async def run_takeoff(args):
    """Run takeoff command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    if not drone.is_armed():
        await drone.arm()
        await asyncio.sleep(1)
    
    if await drone.takeoff(args.altitude):
        print(f"Takeoff to {args.altitude}m initiated")
    else:
        print("Takeoff failed")
        sys.exit(1)
    
    await drone.disconnect()


async def run_land(args):
    """Run land command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    if await drone.land():
        print("Landing initiated")
    else:
        print("Landing failed")
        sys.exit(1)
    
    await drone.disconnect()


async def run_rtl(args):
    """Run RTL command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    if await drone.return_to_home():
        print("RTL initiated")
    else:
        print("RTL failed")
        sys.exit(1)
    
    await drone.disconnect()


async def run_status(args):
    """Run status command."""
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    def print_status(state):
        print("\n" + "=" * 40)
        print(f"Status: {state.status.name}")
        print(f"Flight Mode: {state.flight_mode.name}")
        print(f"Armed: {state.armed}")
        print(f"Position: N={state.position.x:.2f}, E={state.position.y:.2f}, D={state.position.z:.2f}")
        print(f"Velocity: Vx={state.velocity.x:.2f}, Vy={state.velocity.y:.2f}, Vz={state.velocity.z:.2f}")
        print(f"Battery: {state.battery.voltage:.1f}V, {state.battery.remaining_percent}%")
        
        roll, pitch, yaw = state.get_euler_angles()
        print(f"Attitude: R={roll:.1f}°, P={pitch:.1f}°, Y={yaw:.1f}°")
        
        if state.gps:
            print(f"GPS: {state.gps.fix_type.name}, {state.gps.satellites} satellites")
        
        print("=" * 40)
    
    drone.subscribe('state_update', print_status)
    
    if args.watch:
        try:
            while drone.is_connected():
                await asyncio.sleep(1)
        except KeyboardInterrupt:
            pass
    else:
        await asyncio.sleep(2)
    
    await drone.disconnect()


async def run_mission(args):
    """Run mission command."""
    import json
    
    drone = DroneManager.create(firmware=args.firmware)
    
    if not await drone.connect(args.connection, args.firmware):
        print("Failed to connect")
        sys.exit(1)
    
    # Parse waypoints
    try:
        waypoints = json.loads(args.waypoints)
    except json.JSONDecodeError as e:
        print(f"Invalid waypoints JSON: {e}")
        sys.exit(1)
    
    # Upload mission
    if await drone.upload_mission(waypoints):
        print(f"Mission uploaded with {len(waypoints)} waypoints")
    else:
        print("Failed to upload mission")
        sys.exit(1)
    
    # Arm and start mission
    if not drone.is_armed():
        await drone.arm()
        await asyncio.sleep(1)
    
    if await drone.start_mission():
        print("Mission started")
        
        # Wait for mission completion
        try:
            while drone.is_connected() and drone.is_flying():
                await asyncio.sleep(5)
        except KeyboardInterrupt:
            print("Mission interrupted")
    else:
        print("Failed to start mission")
        sys.exit(1)
    
    await drone.disconnect()


def main():
    """Main CLI entry point."""
    parser = create_parser()
    args = parser.parse_args()
    
    if not args.command:
        parser.print_help()
        sys.exit(1)
    
    # Run command
    commands = {
        'connect': run_connect,
        'arm': run_arm,
        'disarm': run_disarm,
        'takeoff': run_takeoff,
        'land': run_land,
        'rtl': run_rtl,
        'status': run_status,
        'mission': run_mission,
    }
    
    command_func = commands.get(args.command)
    if command_func:
        asyncio.run(command_func(args))
    else:
        parser.print_help()
        sys.exit(1)


if __name__ == "__main__":
    main()
