#!/usr/bin/env python3
"""Turn a ros2 bag of your robot's motion into a CSV trajectory, and check it.

Steps:
    1. Open the bag and find the JointState topic (normally /joint_states).
    2. Read every message, keep the 6 arm joints (names may have a prefix), with their time.
    3. Resample to a fixed rate (default 20 rows per second) and cut the still start and end.
    4. Run the safety checks (the lab runs the same ones before the real robot moves).
    5. Write the CSV.

Run:
    ros2 run ur3e_traj_tools bag_to_csv my_bag                 # writes my_bag.csv
    ros2 run ur3e_traj_tools bag_to_csv my_bag -o alice.csv
Exit code 0 = CSV written and all checks passed, 1 = a check failed (CSV still written), 2 = error.
"""

import argparse
import os
import sys

import numpy as np
import yaml

from ur3e_traj_tools.ur3e import check, match_joints, resample, summary, trim, write_csv


def open_bag(path):
    """Open a bag folder for reading. Returns (reader, {topic: type})."""
    import rosbag2_py                       # comes with ROS 2

    meta_file = os.path.join(path, 'metadata.yaml')
    if not os.path.isfile(meta_file):
        raise ValueError(f'{path} is not a bag folder (no metadata.yaml in it)')
    with open(meta_file) as f:
        storage = yaml.safe_load(f)['rosbag2_bagfile_information']['storage_identifier']
    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
    except RuntimeError as e:
        hint = (' Record again with  --storage sqlite3  (the lab PCs run ROS 2 Humble).'
                if storage != 'sqlite3' else '')
        raise ValueError(f'cannot open {path} (storage "{storage}"): {e}.{hint}')
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    return reader, types


def pick_topic(types, wanted):
    """The JointState topic to read: `wanted` if given, else /joint_states, else the only one."""
    js = [t for t, ty in types.items() if ty == 'sensor_msgs/msg/JointState']
    if wanted:
        if wanted not in types:
            raise ValueError(f'topic {wanted} is not in the bag. Topics: {sorted(types)}')
        return wanted
    if '/joint_states' in js:
        return '/joint_states'
    if len(js) == 1:
        return js[0]
    raise ValueError(f'no single JointState topic in the bag (found {js or "none"}). '
                     'Record /joint_states, or pass --topic')


def read_joint_states(reader, topic):
    """All messages on `topic` -> times (N,) [s] and q (N, 6) [rad], in the CSV joint order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState

    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    times, q, idx_for = [], [], {}
    skipped = 0
    while reader.has_next():
        _, data, t_bag = reader.read_next()
        msg = deserialize_message(data, JointState)
        names = tuple(msg.name)
        if names not in idx_for:
            idx_for[names] = match_joints(names)
        idx = idx_for[names]
        if idx is None or len(msg.position) < len(names):
            skipped += 1                    # not the arm (e.g. gripper joints only)
            continue
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        times.append(stamp if stamp > 0 else t_bag * 1e-9)   # no stamp: use the recording time
        q.append([msg.position[i] for i in idx])
    if not times:
        seen = [list(n) for n in idx_for][:3]
        raise ValueError(f'no message on {topic} has the 6 UR arm joints. Joint names seen: {seen}')
    return np.array(times), np.array(q), skipped


def main(argv=None):
    p = argparse.ArgumentParser(description='ros2 bag of a UR3e motion -> checked CSV trajectory')
    p.add_argument('bag', help='bag folder (from ros2 bag record)')
    p.add_argument('-o', '--output', help='CSV file to write (default: <bag>.csv)')
    p.add_argument('--topic', help='JointState topic (default: /joint_states)')
    p.add_argument('--rate', type=float, default=20.0, help='rows per second (default 20)')
    p.add_argument('--max-joint-speed', type=float, default=1.0, help='rad/s (default 1.0)')
    p.add_argument('--min-tool-z', type=float, default=0.05, help='m above the robot base (default 0.05)')
    a = p.parse_args(argv)

    bag = a.bag.rstrip('/')
    out = a.output or os.path.basename(bag) + '.csv'
    try:
        reader, types = open_bag(bag)
        topic = pick_topic(types, a.topic)
        t_raw, q_raw, skipped = read_joint_states(reader, topic)
    except ValueError as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 2

    print(f'Read {len(t_raw)} messages from {topic}'
          + (f' ({skipped} without the arm joints skipped)' if skipped else ''))
    times, q = trim(*resample(t_raw, q_raw, a.rate))
    write_csv(out, times, q)
    print(f'Wrote {out}: {summary(times, q)}')

    problems = check(times, q, a.max_joint_speed, a.min_tool_z)
    if problems:
        print('\nCHECKS FAILED: the lab will not play this file as it is:')
        for pr in problems:
            print(f'  - {pr}')
        return 1
    print('All checks passed.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
