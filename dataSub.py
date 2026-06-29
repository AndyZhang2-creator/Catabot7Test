import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

GPS_PREFIX = 7
STATE_PREFIX = 8
OBJ_STRIDE = 7

class ArraySubscriber(Node):
    def __init__(self):
        super().__init__('array_subscriber')
        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/output/vec',
            self.listener_callback,
            10
        )
        self.all_data = []  # This will store all received pair arrays
        self.get_logger().info("Subscribed to /output/vec")

    def listener_callback(self, msg):
        flat_data = msg.data
        print(f"[dataSub] Message received, {len(flat_data)} values")

        # GPS: indices 0-6 [lat, lon, alt, heading, speed, fix_type, sats]
        if len(flat_data) >= GPS_PREFIX:
            lat, lon, alt, heading, speed, fix_type, sats = flat_data[0:GPS_PREFIX]
            print(
                f"  GPS  lat={lat:.6f} lon={lon:.6f} alt={alt:.1f}m "
                f"hdg={heading:.1f}° spd={speed:.2f}m/s "
                f"fix={int(fix_type)} sats={int(sats)}"
            )

        object_start = GPS_PREFIX
        if len(flat_data) >= STATE_PREFIX and (len(flat_data) - STATE_PREFIX) % OBJ_STRIDE == 0:
            rtd_temp_c = flat_data[GPS_PREFIX]
            print(f"  RTD  temp={rtd_temp_c:.3f} C")
            object_start = STATE_PREFIX

        current_pairs = []

        # Per-object data starts after the fixed state prefix, 7 floats each
        for i in range(object_start, len(flat_data), OBJ_STRIDE):
            if i + 6 < len(flat_data):
                depth = flat_data[i]
                angle = flat_data[i + 1]
                width = flat_data[i + 2]
                if flat_data[i+3] == 1:
                    collide = True
                else:
                    collide = False
                if flat_data[i+4] == 1:
                    ObjSide = "right"
                else:
                    ObjSide = "left"
                angleLeft = flat_data[i+5]
                angleRight = flat_data[i+6]
                current_pairs.append([depth, angle, width, collide, ObjSide, angleLeft, angleRight])

        # Store the current message's pairs into the master list
        #self.all_data.append(current_pairs)
        if len(current_pairs) > 0:
        # Print the updated data
            print("Current list of all received arrays:")

           # print(f"Message {idx + 1}: {pair_list}")
            print(current_pairs)

def main(args=None):
    rclpy.init(args=args)
    node = ArraySubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
