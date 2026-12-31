// Simulation only. Same ideal flatness model as PerfectDrone, with a co-located
// IMU and lidar. No truth odometry, world cloud or TF is consumed here.
#include <rosgraph_msgs/Clock.h>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <pcl_conversions/pcl_conversions.h>
#include <marsim_render/marsim_render.hpp>

using V = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
using Command = quadrotor_msgs::PositionCommand;
struct State {
    V position;
    Q orientation;
    ros::Time stamp;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "lio_sensors");
    ros::NodeHandle n("~");
    const std::string file = n.param<std::string>("config_path", "");
    const auto cfg = YAML::LoadFile(file);
    const auto p = cfg["init_position"];
    State current{{p["x"].as<double>(), p["y"].as<double>(), p["z"].as<double>()},
                  Q(Eigen::AngleAxisd(cfg["init_yaw"].as<double>(), V::UnitZ())), {}};
    marsim::MarsimRender renderer(file);
    auto lidar = n.advertise<sensor_msgs::PointCloud2>("/quad0_pcl_render_node/sensor_cloud", 2);
    auto imu = n.advertise<sensor_msgs::Imu>("/quad_0/imu", 100);
    auto reference = n.advertise<nav_msgs::Odometry>("/evaluation/truth", 20);

    auto clock = n.advertise<rosgraph_msgs::Clock>("/clock", 1);
    V force(0, 0, 9.81);
    Q previous = current.orientation;
    auto commands = n.subscribe<Command>("/planning/pos_cmd", 1, [&](const Command::ConstPtr& msg) {
        current.position = V(msg->position.x, msg->position.y, msg->position.z);
        force = V(msg->acceleration.x, msg->acceleration.y, msg->acceleration.z + 9.81);
        Eigen::Matrix3d body;
        body.col(2) = force.normalized();
        body.col(1) = body.col(2).cross(V(cos(msg->yaw), sin(msg->yaw), 0)).normalized();
        body.col(0) = body.col(1).cross(body.col(2));
        current.orientation = Q(body).normalized();
    });
    // Pause simulated time while rendering. CPU rasterization can take longer
    // than a complete scan period on software-only Docker hosts.
    const double dt = .005;
    const int every = std::lround(1.0 / (dt * cfg["sensing_rate"].as<double>()));
    rosgraph_msgs::Clock sim;
    sim.clock = ros::Time(1000, 0);
    for (uint64_t step = 0; ros::ok(); ++step) {
        ros::spinOnce();
        sim.clock += ros::Duration(dt);
        clock.publish(sim);
        const auto now = sim.clock;
        Eigen::AngleAxisd delta(previous.conjugate()*current.orientation);
        const V gyro = delta.axis()*(delta.angle()/dt);
        const V acc = current.orientation.conjugate()*force;
        previous = current.orientation;
        current.stamp = now;
        sensor_msgs::Imu m;
        m.header.stamp = now;
        m.header.frame_id = "imu";
        m.orientation_covariance[0] = -1;  // no attitude measurement
        m.angular_velocity.x = gyro.x();
        m.angular_velocity.y = gyro.y();
        m.angular_velocity.z = gyro.z();
        m.linear_acceleration.x = acc.x();
        m.linear_acceleration.y = acc.y();
        m.linear_acceleration.z = acc.z();
        imu.publish(m);
        nav_msgs::Odometry ref;
        ref.header.stamp = now;
        ref.header.frame_id = "world";
        ref.child_frame_id = "truth_body";
        auto &pose = ref.pose.pose;
        pose.position.x = current.position.x();
        pose.position.y = current.position.y();
        pose.position.z = current.position.z();
        pose.orientation.x = previous.x();
        pose.orientation.y = previous.y();
        pose.orientation.z = previous.z();
        pose.orientation.w = previous.w();
        reference.publish(ref);
        if (step % every == 0) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
            renderer.renderOnceInBody(current.position.cast<float>(), current.orientation.cast<float>(),
                                      now.toSec(), cloud);
            sensor_msgs::PointCloud2 msg;
            pcl::toROSMsg(*cloud, msg);
            msg.header.frame_id = "lidar";
            msg.header.stamp = now;
            lidar.publish(msg);
        }
        ros::WallDuration(dt).sleep();
    }
}
