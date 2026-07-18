#!/usr/bin/env python3
"""Enable CARLA Traffic Manager autopilot for every vehicle except the ego (role 'hero').

Keep this script RUNNING while you want the NPC traffic to drive — the Traffic
Manager lives inside this client connection, so exiting the script (Ctrl-C)
stops the traffic. On exit, autopilot is disabled again.

Usage:
    python3 traffic_autopilot.py [--host localhost] [--port 2000] [--speed-diff 40]
"""
import argparse
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=2000)
    ap.add_argument('--tm-port', type=int, default=8000)
    ap.add_argument('--speed-diff', type=float, default=40.0,
                    help='percentage below speed limit NPCs drive (higher = slower traffic)')
    ap.add_argument('--limit', type=int, default=10,
                    help='max NPCs to activate, nearest to the ego first (0 = all; '
                         'keep this low on small GPUs — waking many vehicles at once can crash the server)')
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(15.0)
    world = client.get_world()

    tm = client.get_trafficmanager(args.tm_port)
    # the ros-bridge owns the world tick; a synchronous TM would only step when
    # ticked by ITS OWN client, so the NPCs would freeze — run the TM async
    tm.set_synchronous_mode(False)
    tm.set_global_distance_to_leading_vehicle(3.0)
    tm.global_percentage_speed_difference(args.speed_diff)

    # in synchronous mode the actor list is empty until a world snapshot arrives;
    # on a cold start (launched with master_launch) the bridge may still be
    # loading the town — wait up to 4 minutes for the spawn
    vehicles = []
    for _ in range(240):
        vehicles = list(world.get_actors().filter('vehicle.*'))
        if vehicles:
            time.sleep(3.0)   # let the rest of the spawn batch appear
            vehicles = list(world.get_actors().filter('vehicle.*'))
            break
        time.sleep(1.0)
    npcs = [v for v in vehicles if v.attributes.get('role_name') != 'hero']
    heroes = [v for v in vehicles if v.attributes.get('role_name') == 'hero']
    if args.limit > 0 and heroes:
        ref = heroes[0].get_transform().location
        npcs.sort(key=lambda v: v.get_transform().location.distance(ref))
        npcs = npcs[:args.limit]
    for v in npcs:
        v.set_autopilot(True, args.tm_port)
        time.sleep(0.2)   # stagger wake-ups to avoid a load spike on the server
    print(f"autopilot ON for {len(npcs)} NPC vehicles (ego 'hero' untouched) - Ctrl-C to stop", flush=True)

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for v in npcs:
            try:
                v.set_autopilot(False, args.tm_port)
            except RuntimeError:
                pass
        print("autopilot OFF")


if __name__ == '__main__':
    main()
