#!/usr/bin/env python3
"""Publish one fog emitter preset after persistent transport readiness checks."""

import argparse
import math
import os
import sys
import time

from gz.msgs10.particle_emitter_pb2 import ParticleEmitter
from gz.transport13 import Node


def requirement(value):
    """Parse TOPIC=MINIMUM_SUBSCRIBERS for argparse."""
    topic, separator, count = value.rpartition('=')
    if not separator or not topic:
        raise argparse.ArgumentTypeError(
            f'expected TOPIC=COUNT, got: {value}')
    try:
        expected = int(count)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f'invalid subscriber count in: {value}')
    if expected < 1:
        raise argparse.ArgumentTypeError(
            f'subscriber count must be positive in: {value}')
    return topic, expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', required=True,
                        help='Primary particle-emitter command topic')
    parser.add_argument('--name', default='emitter',
                        help='Emitter name stored in the message')
    parser.add_argument('--require', action='append', default=[],
                        type=requirement, metavar='TOPIC=COUNT',
                        help='Required subscribers; may be repeated')
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--robot-topic',
                        help='Topic that must have a publisher before emission')
    parser.add_argument('--gui-topic',
                        help='Optional GUI topic that must have a publisher before emission')
    parser.add_argument('--settle-seconds', type=float, default=0.0,
                        help='Extra delay after discovery checks pass before publishing')
    parser.add_argument('--wait-file',
                        help='Optional file that must exist before emission')
    parser.add_argument('--emitting', choices=('true', 'false'))
    parser.add_argument('--rate', type=float)
    parser.add_argument('--size', type=float, nargs=3, metavar=('X', 'Y', 'Z'))
    parser.add_argument('--particle-size', type=float, nargs=3,
                        metavar=('X', 'Y', 'Z'))
    args = parser.parse_args()

    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    if not math.isfinite(args.settle_seconds) or args.settle_seconds < 0:
        parser.error('--settle-seconds must be finite and non-negative')
    if args.rate is not None and (not math.isfinite(args.rate) or args.rate < 0):
        parser.error('--rate must be finite and non-negative')
    for label, values in (('--size', args.size),
                          ('--particle-size', args.particle_size)):
        if values is not None and (
                not all(math.isfinite(v) and v >= 0 for v in values)):
            parser.error(f'{label} values must be finite and non-negative')

    requirements = list(args.require)
    if not requirements:
        parser.error('at least one --require TOPIC=COUNT is required')
    if all(topic != args.topic for topic, _ in requirements):
        requirements.insert(0, (args.topic, 1))

    def remove_wait_file():
        if args.wait_file:
            try:
                os.unlink(args.wait_file)
            except FileNotFoundError:
                pass

    node = Node()
    publisher = node.advertise(args.topic, ParticleEmitter)
    if not publisher.valid():
        print(f'Could not advertise fog emitter topic: {args.topic}',
              file=sys.stderr, flush=True)
        return 1

    deadline = time.monotonic() + args.timeout
    last_report = time.monotonic()
    stable_checks = 0
    previous_counts = None
    counts = {}
    robot_publishers = 0
    gui_publishers = 0
    wait_file_ready = False
    while True:
        robot_ready = not args.robot_topic
        if args.robot_topic:
            try:
                publishers, _ = node.topic_info(args.robot_topic)
                robot_publishers = len(publishers)
                robot_ready = robot_publishers >= 1
            except Exception:
                robot_publishers = 0
                robot_ready = False
        gui_ready = not args.gui_topic
        if args.gui_topic:
            try:
                publishers, _ = node.topic_info(args.gui_topic)
                gui_publishers = len(publishers)
                gui_ready = gui_publishers >= 1
            except Exception:
                gui_publishers = 0
                gui_ready = False
        wait_file_ready = not args.wait_file or os.path.exists(args.wait_file)

        for topic, _ in requirements:
            try:
                _, subscribers = node.topic_info(topic)
                counts[topic] = len(subscribers)
            except Exception:
                # Discovery can briefly fail while the world is starting.
                counts[topic] = 0

        connected = publisher.has_connections()
        ready = (robot_ready and gui_ready and wait_file_ready and connected and
                 all(counts[topic] >= expected
                     for topic, expected in requirements))
        if ready:
            if counts == previous_counts:
                stable_checks += 1
            else:
                stable_checks = 1
                previous_counts = dict(counts)
        else:
            stable_checks = 0
            previous_counts = None

        # Stable discovery plus an authenticated publisher connection avoids
        # the one-shot registration races of short-lived CLI publishers.
        if stable_checks >= 3:
            break
        now = time.monotonic()
        if now - last_report >= 1.0:
            details = ', '.join(
                f'{topic}: {counts[topic]}/{expected}'
                for topic, expected in requirements)
            gui_detail = f'gui_publishers={gui_publishers}; ' if args.gui_topic else ''
            print(f'Fog startup waiting: {details}; '
                  f'robot_publishers={robot_publishers}; '
                  f'{gui_detail}'
                  f'wait_file_ready={wait_file_ready}; '
                  f'publisher_connected={connected}', flush=True)
            last_report = now
        if now >= deadline:
            remove_wait_file()
            details = ', '.join(
                f'{topic}: {counts[topic]}/{expected}'
                for topic, expected in requirements)
            print(
                f'Fog emitter subscribers did not become ready within '
                f'{args.timeout:g}s ({details})',
                file=sys.stderr, flush=True)
            return 1
        time.sleep(0.1)

    print('Fog emitter subscribers ready; applying startup command', flush=True)
    print('Fog subscriber counts: ' + ', '.join(
        f'{topic}={counts[topic]}' for topic, _ in requirements), flush=True)
    gui_detail = f'gui_publishers={gui_publishers}; ' if args.gui_topic else ''
    print(f'Fog startup gates: robot_publishers={robot_publishers}; '
          f'{gui_detail}'
          f'wait_file_ready={wait_file_ready}; '
          f'publisher_connected={connected}', flush=True)

    if args.settle_seconds > 0:
        print(f'Settling {args.settle_seconds:g}s before publishing startup command',
              flush=True)
        time.sleep(args.settle_seconds)

    message = ParticleEmitter()
    message.name = args.name
    if args.emitting is not None:
        message.emitting.data = args.emitting == 'true'
    if args.rate is not None:
        message.rate.data = args.rate
    if args.size is not None:
        message.size.x, message.size.y, message.size.z = args.size
    if args.particle_size is not None:
        (message.particle_size.x, message.particle_size.y,
         message.particle_size.z) = args.particle_size

    publisher.publish(message)
    remove_wait_file()
    print('Fog startup preset published: ' +
          str(message).replace('\n', ' '), flush=True)
    # Let the persistent publisher flush before process teardown.
    time.sleep(0.2)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
