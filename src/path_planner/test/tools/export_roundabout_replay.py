#!/usr/bin/env python3
"""Export bag inputs for SUHYEON_ROUNDABOUT_REPLAY regression test.

Usage: python3 export_roundabout_replay.py INPUT.bag OUTPUT.bin
The test holds recorded Ego poses fixed; it is not a closed-loop simulation.
"""
import io
import struct
import sys
import rosbag


def main():
    inputs = ['/localization/ego', '/vehicle/competition_status', '/objects']
    latest = {}
    with rosbag.Bag(sys.argv[1]) as bag, open(sys.argv[2], 'wb') as output:
        start = bag.get_start_time()
        for topic, message, stamp in bag.read_messages(topics=inputs + ['/local_path']):
            if topic != '/local_path':
                latest[topic] = message
                continue
            if len(latest) != len(inputs):
                continue
            output.write(struct.pack('<d', stamp.to_sec() - start))
            for item in [latest[name] for name in inputs] + [message]:
                buffer = io.BytesIO()
                item.serialize(buffer)
                data = buffer.getvalue()
                output.write(struct.pack('<I', len(data)))
                output.write(data)


if __name__ == '__main__':
    main()
