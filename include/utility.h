#pragma once
#ifndef _UTILITY_LIDAR_ODOMETRY_H_
#define _UTILITY_LIDAR_ODOMETRY_H_
#define PCL_NO_PRECOMPILE 

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <opencv2/opencv.hpp>

#include <unordered_map>

// Workaround for PCL/FLANN C++17 serialization issue
namespace flann {
    namespace serialization {
        template <typename Archive, typename Key, typename Value>
        void serialize(Archive& ar, std::unordered_map<Key, Value>& map) {
            // Empty implementation to allow compilation with C++17
            // LIO-SAM does not use FLANN serialization to disk
        }
    }
}

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h> 
#include <pcl_conversions/pcl_conversions.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Dense>
 
#include <vector>
#include <cmath>
#include <algorithm>
#include <queue>
#include <deque>
#include <iostream>
#include <fstream>
#include <ctime>
#include <cfloat>
#include <iterator>
#include <sstream>
#include <string>
#include <limits>
#include <iomanip>
#include <array>
#include <thread>
#include <mutex>
#include <unistd.h>

using namespace std;

typedef pcl::PointXYZI PointType;

enum class SensorType { VELODYNE, OUSTER, LIVOX };

class ParamServer
{
public:

    rclcpp::Node::SharedPtr node;

    std::string robot_id;

    //Topics
    string pointCloudTopic;
    string imuTopic;
    string odomTopic;
    string gpsTopic;

    //Frames
    string lidarFrame;
    string baselinkFrame;
    string odometryFrame;
    string mapFrame;

    // GPS Settings
    bool useImuHeadingInitialization;
    bool useGpsElevation;
    float gpsCovThreshold;
    float poseCovThreshold;

    // Save pcd
    bool savePCD;
    string savePCDDirectory;

    // Lidar Sensor Configuration
    SensorType sensor;
    int N_SCAN;
    int Horizon_SCAN;
    int downsampleRate;
    float lidarMinRange;
    float lidarMaxRange;

    // IMU
    float imuAccNoise;
    float imuGyrNoise;
    float imuAccBiasN;
    float imuGyrBiasN;
    float imuGravity;
    float imuRPYWeight;
    vector<double> extRotV;
    vector<double> extRPYV;
    vector<double> extTransV;
    Eigen::Matrix3d extRot;
    Eigen::Matrix3d extRPY;
    Eigen::Vector3d extTrans;
    Eigen::Quaterniond extQRPY;

    // LOAM
    float edgeThreshold;
    float surfThreshold;
    int edgeFeatureMinValidNum;
    int surfFeatureMinValidNum;

    // voxel filter paprams
    float odometrySurfLeafSize;
    float mappingCornerLeafSize;
    float mappingSurfLeafSize ;

    float z_tollerance; 
    float rotation_tollerance;

    // CPU Params
    int numberOfCores;
    double mappingProcessInterval;

    // Surrounding map
    float surroundingkeyframeAddingDistThreshold; 
    float surroundingkeyframeAddingAngleThreshold; 
    float surroundingKeyframeDensity;
    float surroundingKeyframeSearchRadius;
    
    // Loop closure
    bool  loopClosureEnableFlag;
    float loopClosureFrequency;
    int   surroundingKeyframeSize;
    float historyKeyframeSearchRadius;
    float historyKeyframeSearchTimeDiff;
    int   historyKeyframeSearchNum;
    float historyKeyframeFitnessScore;

    // global map visualization radius
    float globalMapVisualizationSearchRadius;
    float globalMapVisualizationPoseDensity;
    float globalMapVisualizationLeafSize;

    ParamServer(rclcpp::Node::SharedPtr node_ptr) : node(node_ptr)
    {
        node->declare_parameter<std::string>("robot_id", "roboat");
        node->get_parameter("robot_id", robot_id);

        node->declare_parameter<std::string>("lio_sam.pointCloudTopic", "points_raw");
        node->get_parameter("lio_sam.pointCloudTopic", pointCloudTopic);
        node->declare_parameter<std::string>("lio_sam.imuTopic", "imu_correct");
        node->get_parameter("lio_sam.imuTopic", imuTopic);
        node->declare_parameter<std::string>("lio_sam.odomTopic", "odometry/imu");
        node->get_parameter("lio_sam.odomTopic", odomTopic);
        node->declare_parameter<std::string>("lio_sam.gpsTopic", "odometry/gps");
        node->get_parameter("lio_sam.gpsTopic", gpsTopic);

        node->declare_parameter<std::string>("lio_sam.lidarFrame", "base_link");
        node->get_parameter("lio_sam.lidarFrame", lidarFrame);
        node->declare_parameter<std::string>("lio_sam.baselinkFrame", "base_link");
        node->get_parameter("lio_sam.baselinkFrame", baselinkFrame);
        node->declare_parameter<std::string>("lio_sam.odometryFrame", "odom");
        node->get_parameter("lio_sam.odometryFrame", odometryFrame);
        node->declare_parameter<std::string>("lio_sam.mapFrame", "map");
        node->get_parameter("lio_sam.mapFrame", mapFrame);

        node->declare_parameter<bool>("lio_sam.useImuHeadingInitialization", false);
        node->get_parameter("lio_sam.useImuHeadingInitialization", useImuHeadingInitialization);
        node->declare_parameter<bool>("lio_sam.useGpsElevation", false);
        node->get_parameter("lio_sam.useGpsElevation", useGpsElevation);
        node->declare_parameter<float>("lio_sam.gpsCovThreshold", 2.0);
        node->get_parameter("lio_sam.gpsCovThreshold", gpsCovThreshold);
        node->declare_parameter<float>("lio_sam.poseCovThreshold", 25.0);
        node->get_parameter("lio_sam.poseCovThreshold", poseCovThreshold);

        node->declare_parameter<bool>("lio_sam.savePCD", false);
        node->get_parameter("lio_sam.savePCD", savePCD);
        node->declare_parameter<std::string>("lio_sam.savePCDDirectory", "/Downloads/LOAM/");
        node->get_parameter("lio_sam.savePCDDirectory", savePCDDirectory);

        std::string sensorStr;
        node->declare_parameter<std::string>("lio_sam.sensor", "");
        node->get_parameter("lio_sam.sensor", sensorStr);
        if (sensorStr == "velodyne")
        {
            sensor = SensorType::VELODYNE;
        }
        else if (sensorStr == "ouster")
        {
            sensor = SensorType::OUSTER;
        }
        else if (sensorStr == "livox")
        {
            sensor = SensorType::LIVOX;
        }
        else
        {
            RCLCPP_ERROR_STREAM(node->get_logger(),
                "Invalid sensor type (must be either 'velodyne' or 'ouster' or 'livox'): " << sensorStr);
            rclcpp::shutdown();
        }

        node->declare_parameter<int>("lio_sam.N_SCAN", 16);
        node->get_parameter("lio_sam.N_SCAN", N_SCAN);
        node->declare_parameter<int>("lio_sam.Horizon_SCAN", 1800);
        node->get_parameter("lio_sam.Horizon_SCAN", Horizon_SCAN);
        node->declare_parameter<int>("lio_sam.downsampleRate", 1);
        node->get_parameter("lio_sam.downsampleRate", downsampleRate);
        node->declare_parameter<float>("lio_sam.lidarMinRange", 1.0);
        node->get_parameter("lio_sam.lidarMinRange", lidarMinRange);
        node->declare_parameter<float>("lio_sam.lidarMaxRange", 1000.0);
        node->get_parameter("lio_sam.lidarMaxRange", lidarMaxRange);

        node->declare_parameter<float>("lio_sam.imuAccNoise", 0.01);
        node->get_parameter("lio_sam.imuAccNoise", imuAccNoise);
        node->declare_parameter<float>("lio_sam.imuGyrNoise", 0.001);
        node->get_parameter("lio_sam.imuGyrNoise", imuGyrNoise);
        node->declare_parameter<float>("lio_sam.imuAccBiasN", 0.0002);
        node->get_parameter("lio_sam.imuAccBiasN", imuAccBiasN);
        node->declare_parameter<float>("lio_sam.imuGyrBiasN", 0.00003);
        node->get_parameter("lio_sam.imuGyrBiasN", imuGyrBiasN);
        node->declare_parameter<float>("lio_sam.imuGravity", 9.80511);
        node->get_parameter("lio_sam.imuGravity", imuGravity);
        node->declare_parameter<float>("lio_sam.imuRPYWeight", 0.01);
        node->get_parameter("lio_sam.imuRPYWeight", imuRPYWeight);
        
        node->declare_parameter<std::vector<double>>("lio_sam.extrinsicRot", std::vector<double>());
        node->get_parameter("lio_sam.extrinsicRot", extRotV);
        node->declare_parameter<std::vector<double>>("lio_sam.extrinsicRPY", std::vector<double>());
        node->get_parameter("lio_sam.extrinsicRPY", extRPYV);
        node->declare_parameter<std::vector<double>>("lio_sam.extrinsicTrans", std::vector<double>());
        node->get_parameter("lio_sam.extrinsicTrans", extTransV);
        
        extRot = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRotV.data(), 3, 3);
        extRPY = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRPYV.data(), 3, 3);
        extTrans = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extTransV.data(), 3, 1);
        extQRPY = Eigen::Quaterniond(extRPY).inverse();

        node->declare_parameter<float>("lio_sam.edgeThreshold", 0.1);
        node->get_parameter("lio_sam.edgeThreshold", edgeThreshold);
        node->declare_parameter<float>("lio_sam.surfThreshold", 0.1);
        node->get_parameter("lio_sam.surfThreshold", surfThreshold);
        node->declare_parameter<int>("lio_sam.edgeFeatureMinValidNum", 10);
        node->get_parameter("lio_sam.edgeFeatureMinValidNum", edgeFeatureMinValidNum);
        node->declare_parameter<int>("lio_sam.surfFeatureMinValidNum", 100);
        node->get_parameter("lio_sam.surfFeatureMinValidNum", surfFeatureMinValidNum);

        node->declare_parameter<float>("lio_sam.odometrySurfLeafSize", 0.2);
        node->get_parameter("lio_sam.odometrySurfLeafSize", odometrySurfLeafSize);
        node->declare_parameter<float>("lio_sam.mappingCornerLeafSize", 0.2);
        node->get_parameter("lio_sam.mappingCornerLeafSize", mappingCornerLeafSize);
        node->declare_parameter<float>("lio_sam.mappingSurfLeafSize", 0.2);
        node->get_parameter("lio_sam.mappingSurfLeafSize", mappingSurfLeafSize);

        node->declare_parameter<float>("lio_sam.z_tollerance", FLT_MAX);
        node->get_parameter("lio_sam.z_tollerance", z_tollerance);
        node->declare_parameter<float>("lio_sam.rotation_tollerance", FLT_MAX);
        node->get_parameter("lio_sam.rotation_tollerance", rotation_tollerance);

        node->declare_parameter<int>("lio_sam.numberOfCores", 2);
        node->get_parameter("lio_sam.numberOfCores", numberOfCores);
        node->declare_parameter<double>("lio_sam.mappingProcessInterval", 0.15);
        node->get_parameter("lio_sam.mappingProcessInterval", mappingProcessInterval);

        node->declare_parameter<float>("lio_sam.surroundingkeyframeAddingDistThreshold", 1.0);
        node->get_parameter("lio_sam.surroundingkeyframeAddingDistThreshold", surroundingkeyframeAddingDistThreshold);
        node->declare_parameter<float>("lio_sam.surroundingkeyframeAddingAngleThreshold", 0.2);
        node->get_parameter("lio_sam.surroundingkeyframeAddingAngleThreshold", surroundingkeyframeAddingAngleThreshold);
        node->declare_parameter<float>("lio_sam.surroundingKeyframeDensity", 1.0);
        node->get_parameter("lio_sam.surroundingKeyframeDensity", surroundingKeyframeDensity);
        node->declare_parameter<float>("lio_sam.surroundingKeyframeSearchRadius", 50.0);
        node->get_parameter("lio_sam.surroundingKeyframeSearchRadius", surroundingKeyframeSearchRadius);

        node->declare_parameter<bool>("lio_sam.loopClosureEnableFlag", false);
        node->get_parameter("lio_sam.loopClosureEnableFlag", loopClosureEnableFlag);
        node->declare_parameter<float>("lio_sam.loopClosureFrequency", 1.0);
        node->get_parameter("lio_sam.loopClosureFrequency", loopClosureFrequency);
        node->declare_parameter<int>("lio_sam.surroundingKeyframeSize", 50);
        node->get_parameter("lio_sam.surroundingKeyframeSize", surroundingKeyframeSize);
        node->declare_parameter<float>("lio_sam.historyKeyframeSearchRadius", 10.0);
        node->get_parameter("lio_sam.historyKeyframeSearchRadius", historyKeyframeSearchRadius);
        node->declare_parameter<float>("lio_sam.historyKeyframeSearchTimeDiff", 30.0);
        node->get_parameter("lio_sam.historyKeyframeSearchTimeDiff", historyKeyframeSearchTimeDiff);
        node->declare_parameter<int>("lio_sam.historyKeyframeSearchNum", 25);
        node->get_parameter("lio_sam.historyKeyframeSearchNum", historyKeyframeSearchNum);
        node->declare_parameter<float>("lio_sam.historyKeyframeFitnessScore", 0.3);
        node->get_parameter("lio_sam.historyKeyframeFitnessScore", historyKeyframeFitnessScore);

        node->declare_parameter<float>("lio_sam.globalMapVisualizationSearchRadius", 1e3);
        node->get_parameter("lio_sam.globalMapVisualizationSearchRadius", globalMapVisualizationSearchRadius);
        node->declare_parameter<float>("lio_sam.globalMapVisualizationPoseDensity", 10.0);
        node->get_parameter("lio_sam.globalMapVisualizationPoseDensity", globalMapVisualizationPoseDensity);
        node->declare_parameter<float>("lio_sam.globalMapVisualizationLeafSize", 1.0);
        node->get_parameter("lio_sam.globalMapVisualizationLeafSize", globalMapVisualizationLeafSize);

        usleep(100);
    }

    sensor_msgs::msg::Imu imuConverter(const sensor_msgs::msg::Imu& imu_in)
    {
        sensor_msgs::msg::Imu imu_out = imu_in;
        // rotate acceleration
        Eigen::Vector3d acc(imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);
        acc = extRot * acc;
        imu_out.linear_acceleration.x = acc.x();
        imu_out.linear_acceleration.y = acc.y();
        imu_out.linear_acceleration.z = acc.z();
        // rotate gyroscope
        Eigen::Vector3d gyr(imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);
        gyr = extRot * gyr;
        imu_out.angular_velocity.x = gyr.x();
        imu_out.angular_velocity.y = gyr.y();
        imu_out.angular_velocity.z = gyr.z();
        // rotate roll pitch yaw
        Eigen::Quaterniond q_from(imu_in.orientation.w, imu_in.orientation.x, imu_in.orientation.y, imu_in.orientation.z);
        Eigen::Quaterniond q_final = q_from * extQRPY;
        imu_out.orientation.x = q_final.x();
        imu_out.orientation.y = q_final.y();
        imu_out.orientation.z = q_final.z();
        imu_out.orientation.w = q_final.w();

        if (sqrt(q_final.x()*q_final.x() + q_final.y()*q_final.y() + q_final.z()*q_final.z() + q_final.w()*q_final.w()) < 0.1)
        {
            RCLCPP_ERROR(node->get_logger(), "Invalid quaternion, please use a 9-axis IMU!");
            rclcpp::shutdown();
        }

        return imu_out;
    }
};

template<typename T>
sensor_msgs::msg::PointCloud2 publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& thisPub, const T& thisCloud, rclcpp::Time thisStamp, std::string thisFrame)
{
    sensor_msgs::msg::PointCloud2 tempCloud;
    pcl::toROSMsg(*thisCloud, tempCloud);
    tempCloud.header.stamp = thisStamp;
    tempCloud.header.frame_id = thisFrame;
    if (thisPub->get_subscription_count() > 0)
        thisPub->publish(tempCloud);
    return tempCloud;
}

template<typename T>
double ROS_TIME(T msg)
{
    return rclcpp::Time(msg->header.stamp).seconds();
}


template<typename T>
void imuAngular2rosAngular(sensor_msgs::msg::Imu *thisImuMsg, T *angular_x, T *angular_y, T *angular_z)
{
    *angular_x = thisImuMsg->angular_velocity.x;
    *angular_y = thisImuMsg->angular_velocity.y;
    *angular_z = thisImuMsg->angular_velocity.z;
}


template<typename T>
void imuAccel2rosAccel(sensor_msgs::msg::Imu *thisImuMsg, T *acc_x, T *acc_y, T *acc_z)
{
    *acc_x = thisImuMsg->linear_acceleration.x;
    *acc_y = thisImuMsg->linear_acceleration.y;
    *acc_z = thisImuMsg->linear_acceleration.z;
}


template<typename T>
void imuRPY2rosRPY(sensor_msgs::msg::Imu *thisImuMsg, T *rosRoll, T *rosPitch, T *rosYaw)
{
    double imuRoll, imuPitch, imuYaw;
    tf2::Quaternion orientation;
    tf2::fromMsg(thisImuMsg->orientation, orientation);
    tf2::Matrix3x3(orientation).getRPY(imuRoll, imuPitch, imuYaw);

    *rosRoll = imuRoll;
    *rosPitch = imuPitch;
    *rosYaw = imuYaw;
}


float pointDistance(PointType p)
{
    return sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
}


float pointDistance(PointType p1, PointType p2)
{
    return sqrt((p1.x-p2.x)*(p1.x-p2.x) + (p1.y-p2.y)*(p1.y-p2.y) + (p1.z-p2.z)*(p1.z-p2.z));
}

#endif