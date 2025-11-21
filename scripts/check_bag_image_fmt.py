#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import rosbag
from sensor_msgs.msg import Image
import sys
import os

class BagImageInfoAnalyzer:
    def __init__(self, bag_path):
        self.bag_path = bag_path
        self.topic_name = "/arena_cam_qc1/image_raw"
        
    def analyze_bag(self):
        if not os.path.exists(self.bag_path):
            print("Error: Bag file does not exist: {}".format(self.bag_path))
            return
        
        try:
            print("Analyzing bag file: {}".format(self.bag_path))
            print("=" * 60)
            
            with rosbag.Bag(self.bag_path, 'r') as bag:
                topics = bag.get_type_and_topic_info().topics
                
                if self.topic_name not in topics:
                    print("Error: Topic {} does not exist in bag file".format(self.topic_name))
                    print("Available topics in bag file:")
                    for topic in topics.keys():
                        print("  - {}".format(topic))
                    return
                
                topic_info = topics[self.topic_name]
                message_count = topic_info.message_count
                message_type = topic_info.msg_type
                
                print("Topic name: {}".format(self.topic_name))
                print("Message type: {}".format(message_type))
                print("Message count: {}".format(message_count))
                print("-" * 60)
                
                for topic, msg, timestamp in bag.read_messages(topics=[self.topic_name]):
                    self.print_image_info(msg, timestamp)
                    break
                    
        except Exception, e:
            print("Error processing bag file: {}".format(e))
    
    def print_image_info(self, msg, timestamp):
        height = msg.height
        width = msg.width
        encoding = msg.encoding
        bit_depth = self.get_bit_depth_from_encoding(encoding)
        frame_rate_info = self.get_frame_rate_info(encoding, width, height, msg.step, msg)
        
        print("Image information:")
        print("  Timestamp: {}".format(rospy.Time.from_sec(timestamp.to_time())))
        print("  Resolution: {} ¡Á {}".format(width, height))
        print("  Encoding: {}".format(encoding))
        print("  Bit depth: {} bits".format(bit_depth))
        print("  Step: {} bytes".format(msg.step))
        print("  Data size: {} bytes".format(len(msg.data)))
        print("  Is bigendian: {}".format(msg.is_bigendian))
        print("  Frame rate information: {}".format(frame_rate_info))
        print("=" * 60)
    
    def get_bit_depth_from_encoding(self, encoding):
        encoding_bit_depth = {
            'mono8': 8, 'mono16': 16,
            'bgr8': 24, 'rgb8': 24,
            'bgra8': 32, 'rgba8': 32,
            'bayer_bggr8': 8, 'bayer_rggb8': 8,
            'bayer_gbrg8': 8, 'bayer_grbg8': 8,
            'yuv422': 16,
            '8UC1': 8, '8UC3': 24, '8UC4': 32,
            '16UC1': 16, '16UC3': 48, '16UC4': 64,
            '32FC1': 32, '32FC3': 96, '32FC4': 128
        }
        
        if encoding in encoding_bit_depth:
            return encoding_bit_depth[encoding]
        
        if encoding.startswith('32FC'):
            return 32 * int(encoding[4:]) if encoding[4:].isdigit() else "Unknown"
        elif encoding.startswith('16UC'):
            return 16 * int(encoding[4:]) if encoding[4:].isdigit() else "Unknown"
        elif encoding.startswith('8UC'):
            return 8 * int(encoding[3:]) if encoding[3:].isdigit() else "Unknown"
            
        return "Unknown"
    
    def get_frame_rate_info(self, encoding, width, height, step, msg):
        expected_size = width * height * (self.get_bit_depth_from_encoding(encoding) // 8)
        if isinstance(expected_size, int):
            if len(msg.data) == expected_size:
                return "Data size meets expectations"
            else:
                return "Data size abnormal: expected {} bytes, actual {} bytes".format(expected_size, len(msg.data))
        return "Unable to calculate expected size"
    
    def analyze_all_image_topics(self):
        if not os.path.exists(self.bag_path):
            print("Error: Bag file does not exist: {}".format(self.bag_path))
            return
        
        try:
            print("Analyzing all image topics in bag file: {}".format(self.bag_path))
            print("=" * 60)
            
            with rosbag.Bag(self.bag_path, 'r') as bag:
                topics = bag.get_type_and_topic_info().topics
                
                image_topics = []
                for topic, topic_info in topics.iteritems():
                    if topic_info.msg_type == 'sensor_msgs/Image':
                        image_topics.append(topic)
                
                if not image_topics:
                    print("No image topics found in bag file")
                    return
                
                print("Found {} image topics:".format(len(image_topics)))
                for i, topic in enumerate(image_topics):
                    print("{}. {}".format(i + 1, topic))
                
                print("-" * 60)
                
                for topic in image_topics:
                    print("\nAnalyzing topic: {}".format(topic))
                    for topic_name, msg, timestamp in bag.read_messages(topics=[topic]):
                        self.print_image_info(msg, timestamp)
                        break
                    
        except Exception, e:
            print("Error processing bag file: {}".format(e))

def main():
    if len(sys.argv) < 2:
        print("Usage: python bag_image_analyzer.py <bag_file_path> [topic_name]")
        print("Example: python bag_image_analyzer.py /path/to/your/bag.bag")
        print("Example: python bag_image_analyzer.py /path/to/your/bag.bag /arena_cam_qc1/image_raw")
        print("\nOptional: Use '--all' parameter to analyze all image topics")
        return
    
    bag_path = sys.argv[1]
    
    if len(sys.argv) >= 3:
        if sys.argv[2] == "--all":
            analyzer = BagImageInfoAnalyzer(bag_path)
            analyzer.analyze_all_image_topics()
        else:
            analyzer = BagImageInfoAnalyzer(bag_path)
            analyzer.topic_name = sys.argv[2]
            analyzer.analyze_bag()
    else:
        analyzer = BagImageInfoAnalyzer(bag_path)
        analyzer.analyze_bag()

if __name__ == '__main__':
    rospy.init_node('bag_image_analyzer', anonymous=True)
    main()
