"""Reading the MCAP rosbag of a session folder (one place for the analysis scripts).

    from bag_io import messages
    for topic, t, msg in messages(session_folder, ['/pursuit/status', '/tf']):
        ...

`t` is the time the recorder received the message [s] (the bag stamp; header stamps, when the
message has one, are inside `msg`). Topics missing from the bag are skipped; topics=None reads
everything. Needs ROS 2 sourced (rosbag2_py).
"""
from pathlib import Path


def messages(bag, topics=None):
    """Yields (topic, t [s], message) in recording order. `bag`: session folder or .mcap file."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(Path(bag)), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topics is not None:
        reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    classes = {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in classes:
            classes[topic] = get_message(types[topic])
        yield topic, stamp * 1e-9, deserialize_message(data, classes[topic])
