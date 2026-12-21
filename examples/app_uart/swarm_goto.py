r"""Forward targets to ESP32-S3 over Crazyradio App Channel, never the flight commander.

python .\swarm_goto.py --target radio://0/80/2M/E7E7E7E701 0.4 0 0 0 --duration 2 --relative --dry-run
Repeat --target URI X Y Z YAW_RAD for each robot. Coordinates in metres.
"""

import argparse
import secrets
import struct
from threading import Event

from micropython.uart2_protocol import GOTO, GOTO_ACK, GOTO_FORMAT, SYNC, VERSION, unpack_target


def goto_packet(x, y, z, yaw_rad, duration_s, relative=False):
    body = struct.pack(GOTO_FORMAT, secrets.randbits(32), x, y, z, yaw_rad, duration_s, int(relative))
    unpack_target(body)
    return SYNC + bytes((VERSION, GOTO)) + body


def send_target(scf, packet):
    channel = scf.cf.appchannel
    expected = packet[:3] + bytes((GOTO_ACK,)) + packet[4:]
    ack = Event()

    def receive(data):
        if data == expected:
            ack.set()

    channel.packet_received.add_callback(receive)
    try:
        channel.send_packet(packet)
        if not ack.wait(4):
            raise TimeoutError(f"{scf.cf.link_uri}: UART forwarding not confirmed; delivery unknown")
        print(scf.cf.link_uri, "UART forwarded", unpack_target(packet[4:])["command_id"])
    finally:
        channel.packet_received.remove_callback(receive)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--target", nargs=5, action="append", required=True,
                        metavar=("URI", "X", "Y", "Z", "YAW_RAD"))
    parser.add_argument("--duration", type=float, default=2.0, help="Requested duration in seconds")
    parser.add_argument("--relative", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="Validate targets without opening radio links")
    args = parser.parse_args()
    targets = {}
    for uri, *coordinates in args.target:
        if not uri.startswith("radio://") or uri in targets:
            parser.error(f"Expected a distinct radio URI: {uri}")
        try:
            packet = goto_packet(*map(float, coordinates), args.duration, args.relative)
        except (ValueError, OverflowError, struct.error) as error:
            parser.error(f"{uri}: {error}")
        targets[uri] = [packet]
        print(uri, unpack_target(packet[4:]))
    if args.dry_run:
        return

    import cflib.crtp
    from cflib.crazyflie.swarm import Swarm

    cflib.crtp.init_drivers()
    with Swarm(targets.keys()) as swarm:
        swarm.parallel_safe(send_target, args_dict=targets)


if __name__ == "__main__":
    main()
