#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <linux/i2c-dev.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <cmath>
#include <tf2/LinearMath/Quaternion.h>

#define MPU6050_ADDR 0x68
#define PWR_MGMT_ 0x6B
#define ACCEL_XOUT_H 0x3B
#define GYRO_XOUT_H 0x43

class MPU6050Node : public rclcpp::Node
{
    public:
        MPU6050Node() : Node("mpu6050_node"){
            this->declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
            
            std::string i2c_device;
            this->get_parameter("i2c_device", i2c_device);

            fd_ = open(i2c_device.c_str(), O_RDWR);

            if(fd_ < 0){
                RCLCPP_ERROR(get_logger(), "Failed to open I2C device");
                rclcpp::shutdown();;
            }

            if(ioctl(fd_, I2C_SLAVE, MPU6050_ADDR) < 0) 
            {
                RCLCPP_ERROR(get_logger(), "Failed to connect to i2c device");
                rclcpp::shutdown();
            }

            writeReg(PWR_MGMT_, 0x00);

            imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);

            timer = this->create_wall_timer( std::chrono::milliseconds(100), 
                std::bind(&MPU6050Node::read_and_publish, this));
            last_time_ = this->get_clock()->now();

            RCLCPP_INFO(get_logger(), "MPU6050 Node started successfully");
        }
    
    private:

        int fd_;
        double pitch_, yaw_, roll_;

        rclcpp::Time last_time_;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
        rclcpp::TimerBase::SharedPtr timer;

        int16_t readWord(uint8_t reg)
        {
            uint8_t buf[2];
            write(fd_, &reg, 1);
            read(fd_, buf, 2); 
            return (buf[0] << 8) | buf[1];
        }

        void writeReg(uint8_t reg, uint8_t value)
        {
            uint8_t buf[2] = {reg, value};
            write(fd_, buf, 2);
        }

        void read_and_publish()
        {
            int16_t ax = readWord(ACCEL_XOUT_H);
            int16_t ay = readWord(ACCEL_XOUT_H + 2);
            int16_t az = readWord(ACCEL_XOUT_H + 4);

            // Read gyroscope
            int16_t gx = readWord(GYRO_XOUT_H);
            int16_t gy = readWord(GYRO_XOUT_H + 2);
            int16_t gz = readWord(GYRO_XOUT_H + 4);

            // Convert raw to SI units
            double accel_scale = 16384.0;
            double gyro_scale = 131.0;

            double ax_g = ax / accel_scale;
            double ay_g = ay / accel_scale;
            double az_g = az / accel_scale;

            double gx_rad = gx / gyro_scale * M_PI / 180.0;
            double gy_rad = gy / gyro_scale * M_PI / 180.0;
            double gz_rad = gz / gyro_scale * M_PI / 180.0;

            // Complementary filter
            auto now = this->get_clock()->now();
            double dt = (now - last_time_).seconds();
            last_time_ = now;

            double accel_pitch = atan2(ay_g, sqrt(ax_g * ax_g + az_g * az_g));
            double accel_roll  = atan2(-ax_g, az_g);

            pitch_ = 0.98 * (pitch_ + gx_rad * dt) + 0.02 * accel_pitch;
            roll_  = 0.98 * (roll_  + gy_rad * dt) + 0.02 * accel_roll;
            yaw_  += gz_rad * dt;  // Note: yaw not corrected by accelerometer

            // Create IMU message
            sensor_msgs::msg::Imu imu_msg;
            imu_msg.header.stamp = now;
            imu_msg.header.frame_id = "imu_link";

            imu_msg.linear_acceleration.x = ax_g * 9.81;
            imu_msg.linear_acceleration.y = ay_g * 9.81;
            imu_msg.linear_acceleration.z = az_g * 9.81;

            imu_msg.angular_velocity.x = gx_rad;
            imu_msg.angular_velocity.y = gy_rad;
            imu_msg.angular_velocity.z = gz_rad;

            tf2::Quaternion q;
            q.setRPY(roll_, pitch_, yaw_);
            imu_msg.orientation.x = q.x();
            imu_msg.orientation.y = q.y();
            imu_msg.orientation.z = q.z();
            imu_msg.orientation.w = q.w();
            imu_pub_->publish(imu_msg);
        }
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MPU6050Node>());
    rclcpp::shutdown();
    return 0;
}