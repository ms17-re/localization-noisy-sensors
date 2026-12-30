"""Write input-only rosbag2 recordings with acquisition stamps and arrival times."""
import argparse
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from .events import load_packets
from .ros_io import TOPICS, TYPES, TIME_OFFSET, to_message, stamp


def write_bag(run):
    run = Path(run)
    target = run / 'input_bag'
    if target.exists():
        raise ValueError(f'Refusing to overwrite bag: {target}')
    packets = load_packets(run / 'inputs.jsonl')
    online = json.loads((run / 'online.json').read_text())
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(target), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for index, (topic, typename) in enumerate([('/clock', 'rosgraph_msgs/msg/Clock')]
                                            + [(TOPICS[k], TYPES[k]) for k in TOPICS]):
        writer.create_topic(rosbag2_py.TopicMetadata(id=index, name=topic, type=typename, serialization_format='cdr'))
    previous = None
    # Only sensor inputs and /clock are recorded, never truth or annotations.
    for packet in packets:
        arrival_ns = round((packet.arrival + TIME_OFFSET) * 1e9)
        if arrival_ns != previous:
            clock = Clock(clock=stamp(packet.arrival + TIME_OFFSET))
            writer.write('/clock', serialize_message(clock), arrival_ns)
            previous = arrival_ns
        writer.write(TOPICS[packet.kind], serialize_message(to_message(packet, online['settings']['wheel_base'])), arrival_ns)
    del writer
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', required=True)
    args = parser.parse_args()
    print(write_bag(args.run))


if __name__ == '__main__':
    main()
