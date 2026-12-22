"""Command-line demo for commanding the DM-MC02 three-finger controller."""

from __future__ import annotations

import argparse
import sys
import time

try:
    import can
except ImportError as exc:  # pragma: no cover - exercised only without dependency
    raise SystemExit("python-can is required: python -m pip install -r requirements.txt") from exc

try:
    from .claw_protocol import (
        CAN_ID_COMMAND,
        CAN_ID_DIAGNOSTIC,
        CAN_ID_FAULT,
        CAN_ID_POSITION,
        CAN_ID_STATUS,
        Opcode,
        PositionFeedback,
        Result,
        State,
        StatusFeedback,
        decode_feedback,
        encode_command,
    )
    from .cxcanfd_bus import CxCanFdBus
except ImportError:
    from claw_protocol import (  # type: ignore
        CAN_ID_COMMAND,
        CAN_ID_DIAGNOSTIC,
        CAN_ID_FAULT,
        CAN_ID_POSITION,
        CAN_ID_STATUS,
        Opcode,
        PositionFeedback,
        Result,
        State,
        StatusFeedback,
        decode_feedback,
        encode_command,
    )
    from cxcanfd_bus import CxCanFdBus  # type: ignore

FEEDBACK_IDS = {CAN_ID_FAULT, CAN_ID_POSITION, CAN_ID_STATUS, CAN_ID_DIAGNOSTIC}
CAN_BITRATE = 1_000_000
HEARTBEAT_PERIOD_SECONDS = 0.2


class Sequence:
    def __init__(self) -> None:
        self.value = int(time.monotonic() * 1000) & 0xFF

    def next(self) -> int:
        self.value = (self.value + 1) & 0xFF
        return self.value


def send(bus, payload: bytes) -> None:
    bus.send(can.Message(arbitration_id=CAN_ID_COMMAND, is_extended_id=False, data=payload))


def print_feedback(identifier: int, feedback) -> None:
    if isinstance(feedback, PositionFeedback):
        a1, a2, a3 = feedback.angles_deg
        print(f"position state={feedback.state.name:<6} deg=[{a1:7.2f}, {a2:7.2f}, {a3:7.2f}]")
    elif isinstance(feedback, StatusFeedback):
        prefix = "FAULT" if identifier == CAN_ID_FAULT else "status"
        print(
            f"{prefix} state={feedback.state.name:<6} result={feedback.result.name:<7} "
            f"fault=0x{feedback.fault_mask:02X} sync={feedback.synchronization_error_deg:.2f}deg "
            f"cmd_age={feedback.command_age_ms}ms"
        )
    else:
        print(
            f"diagnostic hall={feedback.hall_codes} duty_permille={feedback.duty_permille} "
            f"counter={feedback.counter}"
        )


def receive_feedback(bus, timeout: float):
    message = bus.recv(timeout)
    if message is None or message.is_extended_id or message.arbitration_id not in FEEDBACK_IDS:
        return None
    try:
        return message.arbitration_id, decode_feedback(message.arbitration_id, bytes(message.data))
    except (ValueError, TypeError):
        return None


def run_motion(bus, sequence: Sequence, target_deg: float, speed_rpm: float,
               relative: bool, timeout: float,
               opcode: Opcode = Opcode.SET_TARGET) -> int:
    action_sequence = sequence.next()
    send(bus, encode_command(action_sequence, opcode,
                             target_deg=target_deg, speed_rpm=speed_rpm,
                             relative=relative))
    deadline = time.monotonic() + timeout
    next_heartbeat = time.monotonic() + HEARTBEAT_PERIOD_SECONDS
    last_position_print = 0.0
    action_acknowledged = False

    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_heartbeat:
            send(bus, encode_command(sequence.next(), Opcode.HEARTBEAT))
            next_heartbeat = now + HEARTBEAT_PERIOD_SECONDS

        received = receive_feedback(bus, min(0.05, max(0.0, next_heartbeat - now)))
        if received is None:
            continue
        identifier, feedback = received
        if isinstance(feedback, PositionFeedback):
            if now - last_position_print >= 0.2:
                print_feedback(identifier, feedback)
                last_position_print = now
            continue
        if not isinstance(feedback, StatusFeedback):
            continue
        # Ignore a queued status from an earlier command.  Heartbeats change
        # the reported sequence after the action has been acknowledged, so
        # only the first action response must match action_sequence.
        if not action_acknowledged:
            if feedback.sequence != action_sequence:
                continue
            action_acknowledged = True
        print_feedback(identifier, feedback)
        if feedback.result is not Result.OK:
            return 2
        if feedback.state is State.FAULT or feedback.fault_mask:
            return 3
        if feedback.state is State.HOLD and feedback.target_reached:
            return 0

    print("motion timed out; sending STOP", file=sys.stderr)
    send(bus, encode_command(sequence.next(), Opcode.STOP))
    return 4


def run_action(bus, sequence: Sequence, opcode: Opcode, wait_seconds: float = 0.4) -> int:
    action_sequence = sequence.next()
    send(bus, encode_command(action_sequence, opcode))
    deadline = time.monotonic() + wait_seconds
    while time.monotonic() < deadline:
        received = receive_feedback(bus, 0.1)
        if received is not None and isinstance(received[1], StatusFeedback):
            feedback = received[1]
            if feedback.sequence != action_sequence:
                continue
            print_feedback(*received)
            return 0 if feedback.result is Result.OK else 2
    print("no status feedback received", file=sys.stderr)
    return 4


def monitor(bus, duration: float) -> int:
    deadline = None if duration <= 0 else time.monotonic() + duration
    while deadline is None or time.monotonic() < deadline:
        received = receive_feedback(bus, 1.0)
        if received is not None:
            print_feedback(*received)
    return 0


def open_bus(args):
    """Open either a python-can backend or the Chuang Xin vendor backend."""

    if args.interface.lower() in {"cxcanfd", "chuangxin", "controlcanfd"}:
        return CxCanFdBus(
            channel=args.channel,
            bitrate=args.bitrate,
            device_index=args.device_index,
            dll_path=args.dll,
        )
    return can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="socketcan",
                        help="python-can interface or cxcanfd for Chuang Xin USBCANFD")
    parser.add_argument("--channel", default="can0",
                        help="CAN channel, e.g. can0, 0 or PCAN_USBBUS1")
    parser.add_argument("--bitrate", type=int, default=CAN_BITRATE)
    parser.add_argument("--dll", default=None,
                        help="ControlCANFD.dll/.so path for --interface cxcanfd; or set CXCANFD_DLL")
    parser.add_argument("--device-index", type=int, default=0,
                        help="Chuang Xin USB device index (default: 0)")
    subparsers = parser.add_subparsers(dest="command", required=True)

    for name, help_text in (("move", "move to a logical angle"),
                            ("relative", "move relative to the current mean angle")):
        command = subparsers.add_parser(name, help=help_text)
        command.add_argument("angle", type=float, help="final worm-output angle in degrees")
        command.add_argument("--speed", type=float, default=4.0,
                             help="final worm-output speed limit in rpm")
        command.add_argument("--timeout", type=float, default=20.0)

    for name, motor, help_text in (
        ("f1", 1, "move motor 1 only"),
        ("f2", 2, "move motor 2 only"),
        ("f3", 3, "move motor 3 only"),
    ):
        command = subparsers.add_parser(name, help=help_text)
        command.set_defaults(motor_opcode=Opcode(motor + 5))
        command.add_argument("angle", type=float,
                             help="absolute logical angle in degrees")
        command.add_argument("--relative", action="store_true",
                             help="treat angle as an increment from this motor's current logical angle")
        command.add_argument("--speed", type=float, default=4.0)
        command.add_argument("--timeout", type=float, default=20.0)

    command = subparsers.add_parser("motor", help="move one selected motor")
    command.add_argument("motor", type=int, choices=(1, 2, 3))
    command.add_argument("angle", type=float,
                         help="absolute logical angle in degrees")
    command.add_argument("--relative", action="store_true",
                         help="treat angle as an increment from the selected motor's current logical angle")
    command.add_argument("--speed", type=float, default=4.0)
    command.add_argument("--timeout", type=float, default=20.0)

    command = subparsers.add_parser(
        "open",
        help="open the claw to the logical 0-degree limit",
    )
    command.add_argument("--speed", type=float, default=4.0)
    command.add_argument("--timeout", type=float, default=20.0)

    command = subparsers.add_parser(
        "grip",
        help="move all three motors to a tested logical grasp angle",
    )
    command.add_argument(
        "angle",
        type=float,
        help="logical closing angle in degrees; calibrate this with an empty grasp or rod",
    )
    command.add_argument("--speed", type=float, default=4.0)
    command.add_argument("--timeout", type=float, default=20.0)
    subparsers.add_parser("stop")
    subparsers.add_parser("zero")
    subparsers.add_parser("clear")
    command = subparsers.add_parser("monitor")
    command.add_argument("--duration", type=float, default=0.0,
                         help="seconds; 0 means run until interrupted")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    sequence = Sequence()
    bus = None
    try:
        bus = open_bus(args)
        if args.command == "move":
            return run_motion(bus, sequence, args.angle, args.speed, False, args.timeout)
        if args.command == "relative":
            return run_motion(bus, sequence, args.angle, args.speed, True, args.timeout)
        if args.command in {"f1", "f2", "f3"}:
            return run_motion(bus, sequence, args.angle, args.speed,
                              args.relative, args.timeout, args.motor_opcode)
        if args.command == "motor":
            opcode = (Opcode.SET_TARGET_M1, Opcode.SET_TARGET_M2,
                      Opcode.SET_TARGET_M3)[args.motor - 1]
            return run_motion(bus, sequence, args.angle, args.speed,
                              args.relative, args.timeout, opcode)
        if args.command == "open":
            return run_motion(bus, sequence, 0.0, args.speed, False, args.timeout)
        if args.command == "grip":
            return run_motion(bus, sequence, args.angle, args.speed, False, args.timeout)
        if args.command == "stop":
            return run_action(bus, sequence, Opcode.STOP)
        if args.command == "zero":
            return run_action(bus, sequence, Opcode.SET_ZERO)
        if args.command == "clear":
            return run_action(bus, sequence, Opcode.CLEAR_FAULT)
        return monitor(bus, args.duration)
    except KeyboardInterrupt:
        return 130
    except (can.CanError, OSError, ValueError) as exc:
        print(f"CAN error: {exc}", file=sys.stderr)
        return 1
    finally:
        if bus is not None:
            bus.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
