#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <vin_fusion/sensors.hpp>
#include <vin_fusion/conversions.hpp>

class FusionNode : public rclcpp::Node {
public:
    FusionNode() : Node("fusion_node") {

        // subscribers
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/camera/camera/imu", 200,
            std::bind(&FusionNode::on_imu, this, std::placeholders::_1)
        );

        vio_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped> (
            "/ov_msckf/poseimu", 50,
            std::bind(&FusionNode::on_vio, this, std::placeholders::_1)
        );
        range_sub_ = create_subscription<sensor_msgs::msg::Range> (
            "/rangefinder/range", 20,
            std::bind(&FusionNode::on_range, this, std::placeholders::_1)
        );
        baro_sub_ = create_subscription<sensor_msgs::msg::FluidPressure>(
            "/mavros/imu/static_pressure", rclcpp::SensorDataQoS(),
            std::bind(&FusionNode::on_baro, this, std::placeholders::_1)
        );
        mag_sub_ = create_subscription<sensor_msgs::msg::MagneticField>(
            "/mavros/imu/mag", rclcpp::SensorDataQoS(),
            std::bind(&FusionNode::on_mag, this, std::placeholders::_1)
        );
        gps_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
            "/mavros/global_position/raw/fix", rclcpp::SensorDataQoS(),
            std::bind(&FusionNode::on_gps_fix, this, std::placeholders::_1)
        );
        gps_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "/mavros/global_position/raw/gps_vel", rclcpp::SensorDataQoS(),
            std::bind(&FusionNode::on_gps_vel, this, std::placeholders::_1)
        ); 

        // publishers
        baro_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/fusion/baro/height", 10
        );
        vio_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/fusion/vio/pose", 10
        );
        range_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/fusion/range/height", 10
        );
        mag_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/fusion/mag/yaw", 10
        );

    }
private:
    void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {

        ImuSample s;
        s.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

        s.gyro = Eigen::Vector3d(msg->angular_velocity.x,
                                 msg->angular_velocity.y,
                                 msg->angular_velocity.z);

        s.accel = Eigen::Vector3d(msg->linear_acceleration.x,
                                  msg->linear_acceleration.y,
                                  msg->linear_acceleration.z
                );

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "imu t=%.3f gyro=[%.3f %.3f %.3f] accel=[%.3f %.3f %.3f]",
            s.t, s.gyro.x(), s.gyro.y(), s.gyro.z(),
            s.accel.x(), s.accel.y(), s.accel.z());
    }

    void on_vio(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        VioPose v;
        v.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        v.p = Eigen::Vector3d(msg->pose.pose.position.x,
                              msg->pose.pose.position.y,
                              msg->pose.pose.position.z);
        v.q = Eigen::Quaterniond(msg->pose.pose.orientation.w,
                                 msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y,
                                 msg->pose.pose.orientation.z);
        v.cov = Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(
            msg->pose.covariance.data());

        auto out = *msg;
        out.header.frame_id = "odom";
        vio_pub_->publish(out);

        vio_roll_ = quat_to_roll(v.q);
        vio_pitch_ = quat_to_pitch(v.q);
        have_vio_att = true;

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "vio t=%.3f p=[%.2f %.2f %.2f] q=[%.3f %.3f %.3f %.3f] "
        "sigma_xyz=[%.3f %.3f %.3f]",
        v.t, v.p.x(), v.p.y(), v.p.z(),
        v.q.w(), v.q.x(), v.q.y(), v.q.z(),
        std::sqrt(v.cov(0,0)), std::sqrt(v.cov(1, 1)), std::sqrt(v.cov(2,2)));
    
                                                                 
    }

    void on_range(const sensor_msgs::msg::Range::SharedPtr msg) {
        RangeSample r;
        r.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        r.range = msg->range;
        r.min_range = msg->min_range;
        r.max_range = msg->max_range;
        r.valid = std::isfinite(r.range) && r.range >= r.min_range && r.range <= r.max_range;

        if (!r.valid) return; // out of range: send nothing
        geometry_msgs::msg::PoseWithCovarianceStamped  out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = "range";
        out.pose.pose.position.z = r.range + 0.10; // sensor is 0.10 m below base_link
        out.pose.covariance[14] = 0.01; // (0.1 m)^2
        range_pub_->publish(out);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "range_finder t=%.3f r=%.3f min_r=%.3f m_r=%.3f v=%d",
        r.t, r.range, r.min_range, r.max_range, static_cast<int>(r.valid));

    }

    void on_baro(const sensor_msgs::msg::FluidPressure::SharedPtr msg) {
        BaroSample b;
        b.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        b.pressure = msg->fluid_pressure;
        b.variance = msg->variance;

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "baro t=%.3f pressure=%.3f variance=%.3f",
        b.t, b.pressure, b.variance);

        if (!p0_ready) {
            baro_sum_ += b.pressure;
            baro_count_++;
            if (baro_count_ == 50) {
                p0_ = baro_sum_ / baro_count_;
                p0_ready = true;
                RCLCPP_INFO(get_logger(), "baro p0 = %.1f Pa", p0_);
            }
            return;
        }
        double h = pressure_to_height(b.pressure, p0_);

        geometry_msgs::msg::PoseWithCovarianceStamped out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = "odom";
        out.pose.pose.position.z = h;
        out.pose.covariance[14] = 0.25;
        baro_pub_->publish(out);
    }

    void on_mag(const sensor_msgs::msg::MagneticField::SharedPtr msg) {
        MagSample m;
        m.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;;
        m.field = Eigen::Vector3d(msg->magnetic_field.x,
                                msg->magnetic_field.y,
                                msg->magnetic_field.z).normalized();
                                
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "mag t=%.3f dir=[%.3f %.3f %.3f] heading=%.1f deg",
        m.t, m.field.x(), m.field.y(), m.field.z(),
        std::atan2(-m.field.y(), m.field.x()) * 180.0 / M_PI);

    }

    void on_gps_fix(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        GpsFix g;
        g.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        g.lat = msg->latitude;
        g.lon = msg->longitude;
        g.alt = msg->altitude;
        g.cov = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
            msg->position_covariance.data());
        g.valid = msg->status.status  >= sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "gps t=%.3f lat=%.7f lon=%.7f alt=%.2f sigma_h=%.2f valid=%d",
        g.t, g.lat, g.lon, g.alt, std::sqrt(g.cov(0,0)), static_cast<int>(g.valid));
    }

    void on_gps_vel(const geometry_msgs::msg::TwistStamped::SharedPtr msg){
        GpsVel v;
        v.t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        v.v = Eigen::Vector3d(msg->twist.linear.x,
                              msg->twist.linear.y,
                              msg->twist.linear.z);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "gps_vel t=%.3f v=[%.2f %.2f %.2f]",
        v.t, v.v.x(), v.v.y(), v.v.z());
    }

    double baro_sum_ = 0.0;
    int baro_count_ = 0;
    double p0_ = 0.0;
    bool p0_ready = false;
    double vio_roll_ = 0.0;
    double vio_pitch_ = 0.0;
    bool have_vio_att = false;



    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vio_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
    rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr baro_sub_;
    rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr gps_vel_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr baro_pub_; 
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vio_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr range_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr mag_pub_;


};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FusionNode>());
    rclcpp::shutdown();
    return 0;
}