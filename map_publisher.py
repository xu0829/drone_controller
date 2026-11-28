#!/usr/bin/env python3
"""Publish a ROS OccupancyGrid from a ROS map YAML and binary PGM image."""
import os
import math

import rospy
import yaml
from nav_msgs.msg import OccupancyGrid


def _pgm_tokens(data, count):
    tokens = []
    i = 0
    while len(tokens) < count:
        while i < len(data):
            if data[i] in b" \t\r\n\v\f":
                i += 1
            elif data[i] == ord("#"):
                while i < len(data) and data[i] not in b"\r\n":
                    i += 1
            else:
                break
        start = i
        while i < len(data) and data[i] not in b" \t\r\n\v\f#":
            i += 1
        if start == i:
            raise ValueError("PGM header ended before all fields were read")
        tokens.append(data[start:i])
    return tokens, i


def read_pgm(path):
    with open(path, "rb") as stream:
        raw = stream.read()
    tokens, offset = _pgm_tokens(raw, 4)
    magic, width, height, maxval = tokens
    if magic not in (b"P5", b"P2"):
        raise ValueError("Expected a P5 or P2 PGM image, got %r" % magic)
    width, height, maxval = int(width), int(height), int(maxval)
    while offset < len(raw) and raw[offset] in b" \t\r\n\v\f":
        offset += 1
        if raw[offset - 1:offset] == b"\n":
            break
    count = width * height
    if magic == b"P2":
        values = [int(x) for x in raw[offset:].split()]
    elif maxval < 256:
        values = list(raw[offset:offset + count])
    else:
        pixels = raw[offset:offset + 2 * count]
        values = [pixels[i] * 256 + pixels[i + 1]
                  for i in range(0, len(pixels), 2)]
    if len(values) != count:
        raise ValueError("PGM pixel count mismatch: expected %d, got %d" %
                         (count, len(values)))
    return width, height, maxval, values


def occupancy(values, maxval, negate, occupied_thresh, free_thresh):
    result = []
    for gray in values:
        probability = gray / float(maxval) if negate else 1.0 - gray / float(maxval)
        if probability > occupied_thresh:
            result.append(100)
        elif probability < free_thresh:
            result.append(0)
        else:
            result.append(-1)
    return result


def load_map(yaml_path):
    with open(yaml_path, "r") as stream:
        metadata = yaml.safe_load(stream)
    image_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)),
                              metadata["image"])
    width, height, maxval, pixels = read_pgm(image_path)
    rows = [pixels[y * width:(y + 1) * width] for y in range(height)]
    bottom_up = [value for row in reversed(rows) for value in row]
    origin = metadata.get("origin", [0.0, 0.0, 0.0])
    return {
        "width": width,
        "height": height,
        "resolution": float(metadata["resolution"]),
        "origin": origin,
        "data": occupancy(bottom_up, maxval,
                           int(metadata.get("negate", 0)),
                           float(metadata.get("occupied_thresh", 0.65)),
                           float(metadata.get("free_thresh", 0.25))),
    }


def main():
    rospy.init_node("static_map_publisher")
    yaml_path = rospy.get_param(
        "~yaml_file", "/root/xu_drone/live/navigation_map/xu_use.yaml")
    frame_id = rospy.get_param("~frame_id", "map")
    loaded = load_map(yaml_path)

    message = OccupancyGrid()
    message.header.frame_id = frame_id
    message.info.map_load_time = rospy.Time.now()
    message.info.resolution = loaded["resolution"]
    message.info.width = loaded["width"]
    message.info.height = loaded["height"]
    message.info.origin.position.x = float(loaded["origin"][0])
    message.info.origin.position.y = float(loaded["origin"][1])
    yaw = float(loaded["origin"][2])
    message.info.origin.orientation.z = math.sin(yaw / 2.0)
    message.info.origin.orientation.w = math.cos(yaw / 2.0)
    message.data = loaded["data"]

    publisher = rospy.Publisher("/map", OccupancyGrid,
                                queue_size=1, latch=True)
    while not rospy.is_shutdown() and publisher.get_num_connections() == 0:
        publisher.publish(message)
        rospy.sleep(1.0)
    publisher.publish(message)
    rospy.loginfo("发布地图 /map：%dx%d, %.3fm/像素, frame=%s",
                  loaded["width"], loaded["height"],
                  loaded["resolution"], frame_id)
    rospy.spin()


if __name__ == "__main__":
    main()
