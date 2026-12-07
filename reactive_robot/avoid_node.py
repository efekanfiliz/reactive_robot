import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from gazebo_msgs.srv import DeleteEntity


class ReactiveObstacleAvoider(Node):
    """2D LiDAR verisini kullanarak 60 saniye boyunca engellerden pürüzsüzce kaçınan ROS 2 düğümü."""

    def __init__(self):
        super().__init__("reactive_obstacle_avoider")

        # reactive_robot.launch.py dosyasından çekilecek hız ve mesafe parametrelerini tanımla
        self.declare_parameter("max_linear_speed", 0.36)
        self.declare_parameter("min_linear_speed", 0.10)
        self.declare_parameter("max_angular_speed", 1.1)
        self.declare_parameter("safe_distance", 1.60)
        self.declare_parameter("danger_distance", 0.38)
        self.declare_parameter("run_duration", 60.0)

        # Launch dosyasından gelen parametre değerlerini değişkenlere ata
        self.max_lin = self.get_parameter("max_linear_speed").value
        self.min_lin = self.get_parameter("min_linear_speed").value
        self.max_ang = self.get_parameter("max_angular_speed").value
        self.safe_dist = self.get_parameter("safe_distance").value
        self.danger_dist = self.get_parameter("danger_distance").value
        self.run_duration = self.get_parameter("run_duration").value

        # Robota doğrusal ve açısal hız komutları göndermek için /cmd_vel yayıncısı (publisher)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Lazer tarayıcı mesafe verilerini okumak için /scan abonesi (subscriber)
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, 10
        )

        # 60 saniye dolduğunda Gazebo ortamındaki sun ışığını silmek için servis istemcisi
        self.delete_client = self.create_client(DeleteEntity, "/delete_entity")

        # Yumuşak hız geçişi, durum log takibi ve simülasyon süresi başlangıç değişkenleri
        self.prev_lin = 0.0
        self.prev_ang = 0.0
        self.prev_target = 0.0
        self.current_state = None
        self.is_finished = False
        self.start_time_ns = None

        # Simülasyon saatini takip ederek tam 60 saniye sonunda görevi sonlandıran zamanlayıcı
        self.shutdown_timer = self.create_timer(0.1, self.check_time_limit)
        self.get_logger().info("Reactive Obstacle Avoider started. Moving for 60 seconds.")

    def clean_ranges(self, raw_slice, cap=3.2):
        """Geçersiz (inf/nan) lazer ölçümlerini üst sınırla değiştirir ve temiz listeyi döndürür."""
        return [
            min(r, cap) if (not math.isnan(r) and not math.isinf(r) and r > 0.12) else cap
            for r in raw_slice
        ]

    def scan_callback(self, msg):
        """Ön yarım küre LaserScan verisinden en açık koridoru bulup pürüzsüz hız komutları üretir."""
        if self.is_finished or not msg.ranges:
            return

        # Simülasyon zamanı (/clock) geldiğinde 60 saniyelik başlangıç anını kaydet
        now_ns = self.get_clock().now().nanoseconds
        if self.start_time_ns is None:
            if now_ns <= 0:
                return
            self.start_time_ns = now_ns
        elif (now_ns - self.start_time_ns) * 1e-9 >= self.run_duration:
            self.time_limit_callback()
            return

        n = len(msg.ranges)
        q = n // 4
        # Ön yarım küreyi sağdan (-90°) sola (+90°) sıralı şekilde birleştir ve temizle
        forward = self.clean_ranges(list(msg.ranges[n - q:n]) + list(msg.ranges[0:q]))
        m = len(forward)
        angles = [math.radians(-90.0 + 180.0 * i / max(m - 1, 1)) for i in range(m)]

        # Köşelere sürtmemek için ani mesafe sıçramalarında yakın engeli robot genişliğince yay
        safe = list(forward)
        step = math.pi / max(m - 1, 1)
        for i in range(m - 1):
            if abs(forward[i + 1] - forward[i]) > 0.22:
                closer = min(forward[i], forward[i + 1])
                pad = max(1, int(math.ceil(math.atan2(0.28, closer) / step)))
                lo, hi = (i + 1, min(m, i + 1 + pad)) if forward[i + 1] > forward[i] else (max(0, i - pad + 1), i + 1)
                for k in range(lo, hi):
                    safe[k] = min(safe[k], closer)

        # Geniş açık geçidi bulmak için pencere ortalaması + yön kararlılığı skoru hesapla
        hw = max(1, m // 24)
        best_i = max(
            range(m),
            key=lambda i: (
                (0.65 * sum(safe[max(0, i - hw):min(m, i + hw + 1)]) / (min(m, i + hw + 1) - max(0, i - hw))
                 + 0.35 * min(safe[max(0, i - hw):min(m, i + hw + 1)]))
                * (1.0 - 0.18 * abs(angles[i]) / (math.pi * 0.5))
                + 0.12 * math.exp(-((angles[i] - self.prev_target) ** 2) / 0.18)
            ),
        )
        self.prev_target = angles[best_i]

        # Ön dar koni (±22°) ve yan güvenlik mesafelerini hesapla
        f_min = min(r for a, r in zip(angles, forward) if abs(a) <= 0.38)
        l_min = min(r for a, r in zip(angles, forward) if a >= 0.66)
        r_min = min(r for a, r in zip(angles, forward) if a <= -0.66)

        # Yan duvara fazla yaklaşılırsa karşı yöne yumuşak itme ekle
        side_push = (1.2 * (0.36 - r_min) / 0.36 if r_min < 0.36 else 0.0) - (
            1.2 * (0.36 - l_min) / 0.36 if l_min < 0.36 else 0.0
        )
        raw_ang = max(-self.max_ang, min(self.max_ang, 1.35 * self.prev_target + side_push))

        # Ön mesafeye ve dönüş şiddetine göre ileri hızı orantısal olarak ayarla
        closeness = max(0.0, min(1.0, (f_min - self.danger_dist) / (self.safe_dist - self.danger_dist)))
        turn_scale = max(0.35, 1.0 - 0.55 * abs(raw_ang) / self.max_ang)
        if f_min < 0.26:
            raw_lin = 0.03
            raw_ang = self.max_ang if l_min >= r_min else -self.max_ang
        else:
            raw_lin = self.min_lin + closeness * turn_scale * (self.max_lin - self.min_lin)

        # Üstel yumuşatma ile ani sarsıntı ve salınımları engelle
        self.prev_lin = 0.35 * raw_lin + 0.65 * self.prev_lin
        self.prev_ang = 0.35 * raw_ang + 0.65 * self.prev_ang

        cmd = Twist()
        cmd.linear.x = float(self.prev_lin)
        cmd.angular.z = float(self.prev_ang)
        self.cmd_pub.publish(cmd)

        # Hareket durumu anlamlı şekilde değiştiğinde terminalde bilgi mesajı göster
        if self.prev_ang > 0.20:
            state = "Started rotating left."
        elif self.prev_ang < -0.20:
            state = "Started rotating right."
        elif abs(self.prev_ang) < 0.12:
            state = "Moving straight."
        else:
            state = self.current_state or "Moving straight."

        if state != self.current_state:
            self.current_state = state
            self.get_logger().info(state)

    def check_time_limit(self):
        """60 saniyelik simülasyon süresi dolduğunda durdurma fonksiyonunu tetikler."""
        if not self.is_finished and self.start_time_ns is not None:
            if (self.get_clock().now().nanoseconds - self.start_time_ns) * 1e-9 >= self.run_duration:
                self.time_limit_callback()

    def time_limit_callback(self):
        """60. saniyede robotu durdurur, /scan aboneliğini kapatır, sun ışığını siler ve düğümü kapatır."""
        if self.is_finished:
            return
        self.is_finished = True
        self.shutdown_timer.cancel()

        self.get_logger().info("Time limit reached. Stopping...")

        # Robotu durdurmak için sıfır hız komutu yayınla
        self.cmd_pub.publish(Twist())

        # /scan topic aboneliğini sonlandır (destroy_subscription)
        if self.scan_sub is not None:
            self.destroy_subscription(self.scan_sub)
            self.scan_sub = None
            self.get_logger().info("Unsubscribed from /scan.")

        # Gazebo /delete_entity servisini çağırarak sun nesnesini ortamdan kaldır
        if self.delete_client.wait_for_service(timeout_sec=2.0):
            req = DeleteEntity.Request()
            req.name = "sun"
            fut = self.delete_client.call_async(req)
            fut.add_done_callback(self.on_sun_deleted)
        else:
            self.get_logger().warn("/delete_entity service unavailable. Shutting down node.")
            rclpy.shutdown()

    def on_sun_deleted(self, fut):
        """Sun nesnesinin silinme sonucunu terminale yazdırır ve ROS 2 düğümünü kapatır."""
        try:
            res = fut.result()
            self.get_logger().info(
                f"Sun entity deleted (success={res.success}). Shutting down node."
            )
        except Exception as e:
            self.get_logger().error(f"Failed to delete sun: {e}")
        finally:
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
