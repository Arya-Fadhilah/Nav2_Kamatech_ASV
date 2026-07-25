import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2, os, sys

def create_bag(bag_path, image_dir, times_file, topic_name="camera"):
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', '')
    )
    writer.create_topic(rosbag2_py.TopicMetadata(
        name=topic_name, type='sensor_msgs/msg/Image', serialization_format='cdr'))

    bridge = CvBridge()

    with open(times_file) as f:
        timestamps = [float(line.strip()) for line in f if line.strip()]

    # KITTI: nama file berurutan angka 6-digit (000000.png, 000001.png, ...)
    # sorted() aman di sini karena panjang digitnya seragam (tidak ada masalah "urutan leksikografis vs numerik")
    image_files = sorted(f for f in os.listdir(image_dir) if f.endswith('.png'))

    if len(timestamps) != len(image_files):
        print(f"PERINGATAN: jumlah timestamp ({len(timestamps)}) != jumlah gambar ({len(image_files)}) — cek datasetmu dulu sebelum lanjut.")
        sys.exit(1)

    for ts, fname in zip(timestamps, image_files):
        img = cv2.imread(os.path.join(image_dir, fname), cv2.IMREAD_GRAYSCALE)
        msg = bridge.cv2_to_imgmsg(img, encoding="mono8")
        ts_ns = int(ts * 1e9)
        msg.header.stamp.sec = ts_ns // 1_000_000_000
        msg.header.stamp.nanosec = ts_ns % 1_000_000_000
        writer.write(topic_name, serialize_message(msg), ts_ns)

    del writer
    print(f"Selesai. Bag tersimpan di: {bag_path}")

if __name__ == "__main__":
    create_bag(
        bag_path=os.path.expanduser("~/kitti00_bag"),
        image_dir=os.path.expanduser("~/ORB_SLAM3/Examples/Monocular/sequences/00/image_0"),
        times_file=os.path.expanduser("~/ORB_SLAM3/Examples/Monocular/sequences/00/times.txt"),
    )