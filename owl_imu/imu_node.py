import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
import importlib 

class IMUNode(Node):
    def __init__(self):
        super().__init__('imu_node')
        
        # --- 1. PARAMETRI ---
        self.declare_parameter('i2c_bus', 1)        
        self.declare_parameter('i2c_address', 0x6b)   
        self.declare_parameter('frequency', 50.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('interface_impl', 'owl_sense.imu_interface:LSM6DSOInterface')

        bus_id = self.get_parameter('i2c_bus').value
        address = self.get_parameter('i2c_address').value
        freq = self.get_parameter('frequency').value
        self.frame_id = self.get_parameter('frame_id').value
        impl_path = self.get_parameter('interface_impl').value

        self.publisher_ = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.get_logger().info(f"Configurazione: Bus {bus_id}, Addr {hex(address)}, Driver: {impl_path}")

        # --- 2. DRIVER ---
        try:
            module_name, class_name = impl_path.split(':')
            module = importlib.import_module(module_name)
            InterfaceClass = getattr(module, class_name)
            self.imu_driver = InterfaceClass(bus_id=bus_id, address=address)
            self.imu_driver.connect()
            self.get_logger().info(f"Driver {class_name} caricato e connesso.")
        except Exception as e:
            self.get_logger().fatal(f"Errore connessione IMU: {e}")
            raise SystemExit(1)

        # --- VARIABILI PER LOGGING (Stile Camera) ---
        self.frame_counter = 0
        self.last_log_time = time.time()
        
        # --- 3. LOOP ---
        self.timer = self.create_timer(1.0/freq, self.publish_imu)

    def publish_imu(self):
        ax, ay, az, gx, gy, gz, timestamp = self.imu_driver.read_data()

        if ax is not None:
            # Pubblicazione ROS
            msg = Imu()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz
            self.publisher_.publish(msg)

            # --- LOGGING PERIODICO (Stile Camera) ---
            self.frame_counter += 1
            now = time.time()
            if now - self.last_log_time >= 2.0: # Ogni 2 secondi
                hz = self.frame_counter / (now - self.last_log_time)
                # Stampiamo Hz e un campione dei dati
                self.get_logger().info(
                    f"IMU: {hz:.1f} Hz | Acc: [{ax:.2f}, {ay:.2f}, {az:.2f}] | Gyro: [{gx:.2f}, {gy:.2f}, {gz:.2f}]"
                )
                self.frame_counter = 0
                self.last_log_time = now

    def destroy_node(self):
        if hasattr(self, 'imu_driver'):
            self.imu_driver.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = IMUNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()