#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "sensor_msgs/msg/channel_float32.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/opencv.hpp"

#include "parameters.h"
#include "scan_planning.h"

using namespace std;

vector<point> point_cloud;
double accumlate_x = 0;
double last_x = 0, last_y = 0;


void pubPathMsg();

point toDepthSystem(point p)
{
    Vector3d p_world, p_imu, p_depth;
    p_world << p.x, p.y, p.z;
    p_imu = R_wi.inverse()*(p_world - T_wi);
    p_depth = R_id.inverse()*(p_imu - T_id);
    return point(p_depth[0], p_depth[1], p_depth[2]);
}

point toWorldSystem(point p)
{
    Vector3d p_world, p_imu, p_depth;
    p_depth << p.x, p.y, p.z;
    p_imu = R_id * p_depth + T_id;
    p_world = R_wi * p_imu + T_wi;
    return point(p_world[0], p_world[1], p_world[2]);
}

double front_dist2obj = DIST2WALL;

class LV2Node : public rclcpp::Node
{
public:
    LV2Node() : Node("lv2")
    {
        pub_path_msg = this->create_publisher<sensor_msgs::msg::PointCloud>("paths_msg", 1);
        sub_pose = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 1, std::bind(&LV2Node::pose_callback, this, std::placeholders::_1));
        sub_depth_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/depth/image_rect_raw", 1, std::bind(&LV2Node::depth_msg_callback, this, std::placeholders::_1));
        sub_rgb_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/color/image_raw", 10, std::bind(&LV2Node::rgb_msg_callback, this, std::placeholders::_1));

        lv2_loop_thread = std::thread(&LV2Node::lv2_loop, this);
    }

    ~LV2Node()
    {
        if (lv2_loop_thread.joinable())
        {
            lv2_loop_thread.join();
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_path_msg;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_pose;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_msg;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_msg;

    std::thread lv2_loop_thread;

    bool LOAD_POSE_COMPLETE = false;
    bool LOAD_DEPTH_COMPLETE = false;
    double last_stamp;

    bool new_pointcloud = false;

    std::vector<sensor_msgs::msg::Image::SharedPtr> rgb_img_buf;
    std::vector<sensor_msgs::msg::Image::SharedPtr> depth_img_buf;
    std::mutex m_buf;
    std::mutex d_buf;

    void getEularAngle()
    {
        Euler_Angle = R_wi.eulerAngles(0,1,2);
        if (Euler_Angle[0] > pi/2 || Euler_Angle[0] < -pi/2)
        {
            if (Euler_Angle[0] > 0) Euler_Angle[0] -= pi;
            else Euler_Angle[0] += pi;
            if (Euler_Angle[1] > 0) Euler_Angle[1] -= pi;
            else Euler_Angle[1] += pi;
            if (Euler_Angle[2] > 0) Euler_Angle[2] -= pi;
            else Euler_Angle[2] += pi;
        }
    }

    double yawDisdtinct(Matrix3d R1, Matrix3d R2)
    {
        Matrix3d dR = R1.inverse()*R2;
        Vector3d euler_angle = dR.eulerAngles(0,1,2);
        double pitch = euler_angle[0];
        double yaw = euler_angle[2];
        if (pitch > pi/2 || pitch < -pi/2)
        {
            if (yaw > 0) yaw -= pi;
            else yaw += pi;
        }
        return yaw;
    }

    double distDistinct(Vector3d T1, Vector3d T2)
    {
        return sqrt(pow(T1[0] - T2[0], 2) + pow(T1[1] - T2[1], 2) + pow(T1[2] - T2[2], 2));
    }

    cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        cv_bridge::CvImagePtr ptr;
        if (img_msg->encoding == "8UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono8";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
        }
        else if (img_msg->encoding == "16UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono16";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO16);
            cv::Mat img_16bit = ptr->image.clone();
            cv::Mat img_8bit;
            img_16bit.convertTo(img_8bit, CV_8U, 1.0 / 256.0);
            return img_8bit;
        }
        else
        {
            ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
        }

        cv::Mat img = ptr->image.clone();
        return img;
    }

    void rgb_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        static int index = 0;
        index ++;
        if (index % 6 != 0)
            return;
        /*cv::Mat rgb_image = getImageFromMsg(img_msg);
        string str = to_string(lv2_loop_times);
        str = "./src/detection/" + str + ".jpg";
        cv::imwrite(str.c_str(), rgb_image);*/
        cv::Mat rgb_image = getImageFromMsg(img_msg);
        cv::imwrite("./src/detection/test.jpg", rgb_image);
    }

    void pose_callback(const nav_msgs::msg::Odometry::SharedPtr pose_msg)
    {
        static int init_finished = 0;
        double _stamp = pose_msg->header.stamp.sec + pose_msg->header.stamp.nanosec * 1e-9;
        double px = pose_msg->pose.pose.position.x;
        double py = pose_msg->pose.pose.position.y;
        double pz = pose_msg->pose.pose.position.z;
        double qx = pose_msg->pose.pose.orientation.x;
        double qy = pose_msg->pose.pose.orientation.y;
        double qz = pose_msg->pose.pose.orientation.z;
        double qw = pose_msg->pose.pose.orientation.w;
        Quaterniond Q(qw, qx, qy, qz);
        Matrix3d _R_wd;
        Matrix3d _R_wi;
        Vector3d _T_wi;

        _R_wd = Q.matrix();
        _T_wi[0] = px;
        _T_wi[1] = py;
        _T_wi[2] = pz;
        _R_wi = _R_wd * R_id.inverse();

        if (init_finished == 0 && _T_wi[2] > 0.1) //0.7
        {
            init_finished = 1;
        }
            

        if (new_pointcloud == 0 && init_finished == 1
            && (distDistinct(last_T_wi, _T_wi) > 0.2 || abs(yawDisdtinct(last_R_wi, _R_wi)) > pi / 8.0)) //Checking approaching here!!!!!!
        {
            last_R_wi = _R_wi;
            last_T_wi = _T_wi;
            last_stamp = _stamp;
            new_pointcloud = 1;
        }
        
        LOAD_POSE_COMPLETE = 1;
    }

    void calculate_depth_info(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        vector<point>().swap(point_cloud);
        vector<double> center_points_z;

        int height = img_msg->height;
        int width = img_msg->width;
        unsigned short *depth_data = (unsigned short*)&img_msg->data[0];


        for (int uy = 0; uy < height; uy+=10)
        {
            for (int ux = 0; ux < width; ux+=10)
            {
                double x, y, z;
                
                x = z*(double(ux) - 318.4213562011719) / 384.7606201171875; // K[2] K[0]
                y = z*(double(uy) - 241.6482391357422) / 384.7606201171875; // K[5] K[4]
                z = *(depth_data + uy*width + ux) / 1000.0;

                point p_depth(x, y, z);
                point p_world = toWorldSystem(p_depth);
                if (z > 0.5 && z < 10.0 && p_world.z > 0.5 && p_world.z < 30.0)
                    point_cloud.push_back(p_world);

                if (abs(ux - 320) < 20 && abs(uy - 240) < 20 && z > 0.5 && z < 10.0)
                    center_points_z.push_back(z);
            }
        }

        if (center_points_z.size() >= 2)
        {
            front_dist2obj = center_points_z.empty() ? 0.0 : 
                std::accumulate(center_points_z.begin(), center_points_z.end(), 0.0) / center_points_z.size();
            cout << "NEW front_dist2obj: " << front_dist2obj << endl;
        }

        cout << "EFFECTIVE POINT CLOUD SIZE: " << point_cloud.size() << endl;
    }

    void depth_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        d_buf.lock();
        depth_img_buf.push_back(img_msg);
        if (depth_img_buf.size() > 30)
            depth_img_buf.erase(depth_img_buf.begin());
        d_buf.unlock();
        LOAD_DEPTH_COMPLETE = 1;
    }

    void pubPathMsg()
    {
        sensor_msgs::msg::PointCloud path;
        for (const auto& point : opt_path_points)
        {
            geometry_msgs::msg::Point32 p;
            p.x = point.x;
            p.y = point.y;
            p.z = point.z;
            path.points.push_back(p);
        }

        sensor_msgs::msg::ChannelFloat32 inte, deci;
        inte.name = "inte";
        deci.name = "deci";
        
        for (const auto& knot : knots)
        {
            float integerPart = static_cast<float>(floor(knot));
            float decimalPart = static_cast<float>(knot - integerPart);
            inte.values.push_back(integerPart);
            deci.values.push_back(decimalPart);
        }
        path.channels.push_back(inte);
        path.channels.push_back(deci);

        pub_path_msg->publish(path);
        RCLCPP_INFO(this->get_logger(), "PUBLISHED path");
    }

    void lv2_loop()
    {
        Matrix3d R_wi_init;
        R_wi_init << 1, 0, 0,
                    0, 0, 1,
                    0, -1, 0;

        int lv2_loop_times = 0;
        readParameters("./parameters_indoor.yaml");

        // INIT CODE HERE

        ScanPlanning SP;
        SP.initBSpline();

        // TO HERE

        rclcpp::Rate rate(10); // 10 Hz

        while (rclcpp::ok())
        {
            while (true)
            {
                if (!LOAD_DEPTH_COMPLETE || !LOAD_POSE_COMPLETE)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                else
                {
                    break;
                }
            }

            
            if (new_pointcloud == 1)
            {
                cout << "*****" << lv2_loop_times << "******" << endl;
                cout << R_wi << endl;
                cout << T_wi << endl;

                chrono::steady_clock::time_point t0 = chrono::steady_clock::now();

                R_wi = last_R_wi;
                T_wi = last_T_wi;

                double dx = T_wi[0] - last_T_wi[0];
                double dy = T_wi[1] - last_T_wi[1];
                double true_yaw = - yawDisdtinct(R_wi, R_wi_init);
                double dx_flat_imu = dx*cos(true_yaw) + dy*sin(true_yaw);
                accumlate_x += dx_flat_imu;

                

                getEularAngle();

                cout << "EULER ANGLES: " << Euler_Angle[0]/pi*180.0 << ", " 
                    << Euler_Angle[1]/pi*180.0 << ", " << Euler_Angle[2]/pi*180.0 << endl;

                d_buf.lock();
                double min_time_gap = 99999;
                int min_time_gap_index = -1;
                for (int i = 0; i < depth_img_buf.size(); i++)
                {
                    double time_depth = depth_img_buf[i]->header.stamp.sec + depth_img_buf[i]->header.stamp.nanosec * 1e-9;
                    double _time_gap = abs(time_depth - last_stamp);
                    if (_time_gap < min_time_gap)
                    { 
                        min_time_gap = _time_gap;
                        min_time_gap_index = i;
                    }
                } 

                calculate_depth_info(depth_img_buf[min_time_gap_index]);

                d_buf.unlock();

                // LOOP CODE HERE

                if (lv2_loop_times == 0)
                {
                    for (auto& knot : SP.scan_knots) {
                        knot += this->get_clock()->now().seconds();
                    }
                }

                if (T_wi[2] > START_HEIGHT)
                {
                    SP.updateBSpline(front_dist2obj);
                }
                    
                opt_path_points = SP.scan_path;
                knots = SP.scan_knots;
                pubPathMsg();
                // TO HERE
            
                lv2_loop_times++;
                new_pointcloud = 0;
            }
            
            
            //cout << "Real time: " << rate.sleep() << endl;

        }
        END:;
        cout << "REACH GOAL EXIT" << endl;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LV2Node>());
    rclcpp::shutdown();
    return 0;
}