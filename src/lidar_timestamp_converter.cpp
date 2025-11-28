#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstring>
#include <algorithm>
#include <limits>
#include <cmath>

// Helper function to get size of a point field datatype
inline int getPointFieldSize(int datatype)
{
    switch (datatype)
    {
        case sensor_msgs::msg::PointField::INT8:
        case sensor_msgs::msg::PointField::UINT8:
            return 1;
        case sensor_msgs::msg::PointField::INT16:
        case sensor_msgs::msg::PointField::UINT16:
            return 2;
        case sensor_msgs::msg::PointField::INT32:
        case sensor_msgs::msg::PointField::UINT32:
        case sensor_msgs::msg::PointField::FLOAT32:
            return 4;
        case sensor_msgs::msg::PointField::FLOAT64:
            return 8;
        default:
            return 0;
    }
}

class LidarTimestampConverter : public rclcpp::Node
{
public:
    LidarTimestampConverter() : Node("lidar_timestamp_converter")
    {
        // Declare parameters
        this->declare_parameter<std::string>("input_topic", "/rslidar_points");
        this->declare_parameter<std::string>("output_topic", "/rslidar_points_converted");
        this->declare_parameter<std::string>("timestamp_field", "timestamp");
        
        // Get parameters
        input_topic_ = this->get_parameter("input_topic").as_string();
        output_topic_ = this->get_parameter("output_topic").as_string();
        timestamp_field_ = this->get_parameter("timestamp_field").as_string();
        
        // Subscribe to input point cloud
        cloud_subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic_,
            10,
            std::bind(&LidarTimestampConverter::cloudCallback, this, std::placeholders::_1)
        );
        
        // Publish converted point cloud
        cloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            output_topic_,
            10
        );
        
        RCLCPP_INFO(this->get_logger(), "Lidar Timestamp Converter started");
        RCLCPP_INFO(this->get_logger(), "  Input topic: %s", input_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Output topic: %s", output_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Timestamp field: %s", timestamp_field_.c_str());
    }

private:
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (msg->data.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Received empty point cloud");
            return;
        }
        
        // Find timestamp field
        int timestamp_offset = -1;
        int timestamp_datatype = -1;
        
        for (const auto& field : msg->fields)
        {
            if (field.name == timestamp_field_)
            {
                timestamp_offset = field.offset;
                timestamp_datatype = field.datatype;
                break;
            }
        }
        
        if (timestamp_offset == -1)
        {
            RCLCPP_ERROR(this->get_logger(), "Timestamp field '%s' not found in point cloud", timestamp_field_.c_str());
            return;
        }
        
        // Find minimum timestamp (scan start time)
        double min_timestamp = std::numeric_limits<double>::max();
        const uint8_t* data_ptr = msg->data.data();
        
        for (uint32_t i = 0; i < msg->width * msg->height; ++i)
        {
            const uint8_t* point_data = data_ptr + i * msg->point_step;
            
            // Check for NaN if point type is float
            float x = *reinterpret_cast<const float*>(point_data + 0);
            float y = *reinterpret_cast<const float*>(point_data + 4);
            float z = *reinterpret_cast<const float*>(point_data + 8);
            if (std::isnan(x) || std::isnan(y) || std::isnan(z))
            {
                continue;
            }

            double timestamp = 0.0;
            
            // Read timestamp based on datatype
            if (timestamp_datatype == sensor_msgs::msg::PointField::FLOAT64)
            {
                timestamp = *reinterpret_cast<const double*>(point_data + timestamp_offset);
            }
            else if (timestamp_datatype == sensor_msgs::msg::PointField::FLOAT32)
            {
                timestamp = static_cast<double>(*reinterpret_cast<const float*>(point_data + timestamp_offset));
            }
            else if (timestamp_datatype == sensor_msgs::msg::PointField::UINT32)
            {
                timestamp = static_cast<double>(*reinterpret_cast<const uint32_t*>(point_data + timestamp_offset));
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Unsupported timestamp datatype: %d", timestamp_datatype);
                return;
            }
            
            // Convert nanoseconds to seconds if needed
            if (timestamp > 1e10)
            {
                timestamp *= 1e-9;
            }
            
            if (timestamp < min_timestamp)
            {
                min_timestamp = timestamp;
            }
        }
        
        // Create output message
        sensor_msgs::msg::PointCloud2 cloud_msg_out;
        cloud_msg_out.header = msg->header;
        // Update stamp to match the start of the scan (min_timestamp)
        // This is crucial for LIO-SAM correctly deskewing the cloud
        cloud_msg_out.header.stamp = rclcpp::Time(static_cast<int64_t>(min_timestamp * 1e9));
        
        cloud_msg_out.height = 1; // Unorganized cloud after filtering
        cloud_msg_out.is_bigendian = msg->is_bigendian;
        cloud_msg_out.is_dense = true; // We will filter NaNs

        
        // Copy all fields except timestamp, add time field
        cloud_msg_out.fields.clear();
        int time_offset = 0;
        
        for (const auto& field : msg->fields)
        {
            if (field.name != timestamp_field_)
            {
                sensor_msgs::msg::PointField new_field = field;
                new_field.offset = time_offset; // Update offset to match compact data
                cloud_msg_out.fields.push_back(new_field);
                
                time_offset += getPointFieldSize(field.datatype) * field.count;
            }
        }
        
        // Add time field
        sensor_msgs::msg::PointField time_field;
        time_field.name = "time";
        time_field.offset = time_offset;
        time_field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        time_field.count = 1;
        cloud_msg_out.fields.push_back(time_field);
        
        // Calculate point step
        cloud_msg_out.point_step = time_offset + sizeof(float);
        
        // Reserve memory (assuming worst case no points filtered)
        cloud_msg_out.data.reserve(msg->width * msg->height * cloud_msg_out.point_step);
        
        int valid_points_count = 0;

        // Copy data and convert timestamp to time
        for (uint32_t i = 0; i < msg->width * msg->height; ++i)
        {
            const uint8_t* src_point = data_ptr + i * msg->point_step;
            
            // Filter NaNs
            float x = *reinterpret_cast<const float*>(src_point + 0);
            float y = *reinterpret_cast<const float*>(src_point + 4);
            float z = *reinterpret_cast<const float*>(src_point + 8);
            if (std::isnan(x) || std::isnan(y) || std::isnan(z))
            {
                continue;
            }

            // Append new point data
            size_t current_offset = cloud_msg_out.data.size();
            cloud_msg_out.data.resize(current_offset + cloud_msg_out.point_step);
            uint8_t* dst_point = cloud_msg_out.data.data() + current_offset;
            
            // Copy all fields except timestamp
            int dst_offset = 0;
            for (const auto& field : msg->fields)
            {
                if (field.name != timestamp_field_)
                {
                    int field_size = getPointFieldSize(field.datatype) * field.count;
                    std::memcpy(dst_point + dst_offset, src_point + field.offset, field_size);
                    dst_offset += field_size;
                }
            }
            
            // Read timestamp and convert to relative time
            double timestamp = 0.0;
            if (timestamp_datatype == sensor_msgs::msg::PointField::FLOAT64)
            {
                timestamp = *reinterpret_cast<const double*>(src_point + timestamp_offset);
            }
            else if (timestamp_datatype == sensor_msgs::msg::PointField::FLOAT32)
            {
                timestamp = static_cast<double>(*reinterpret_cast<const float*>(src_point + timestamp_offset));
            }
            else if (timestamp_datatype == sensor_msgs::msg::PointField::UINT32)
            {
                timestamp = static_cast<double>(*reinterpret_cast<const uint32_t*>(src_point + timestamp_offset));
            }
            
            // Convert nanoseconds to seconds if needed
            if (timestamp > 1e10)
            {
                timestamp *= 1e-9;
            }
            
            // Calculate relative time (time since scan start)
            float relative_time = static_cast<float>(timestamp - min_timestamp);
            *reinterpret_cast<float*>(dst_point + time_offset) = relative_time;
            
            valid_points_count++;
        }
        
        // Update width and row_step
        cloud_msg_out.width = valid_points_count;
        cloud_msg_out.row_step = cloud_msg_out.point_step * cloud_msg_out.width;
        
        // Publish converted point cloud
        cloud_publisher_->publish(cloud_msg_out);
    }
    
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
    std::string input_topic_;
    std::string output_topic_;
    std::string timestamp_field_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarTimestampConverter>());
    rclcpp::shutdown();
    return 0;
}

