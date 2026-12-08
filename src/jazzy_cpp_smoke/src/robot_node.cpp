#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class Robot
{public:
double speed=0;
double turn=0;
int zhuangtai=0;};

Robot xiaobai;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr fasong;

void jieshou(const sensor_msgs::msg::LaserScan &xiaoxi)
{int mid=xiaoxi.ranges.size()/2;
    double qian=xiaoxi.ranges[mid];
    if(qian<1.5)
{xiaobai.speed=0;
xiaobai.turn=0;
if(xiaobai.zhuangtai!=2)
{std::cout<<"雷达发现前方有墙！距离="<<qian<<" 米，紧急刹车"<<std::endl;
xiaobai.zhuangtai=2;}}
else
{xiaobai.speed=0.5;
xiaobai.turn=0;
if(xiaobai.zhuangtai!=1)
{std::cout<<"前方畅通，雷达距离="<<qian<<" 米，继续前进"<<std::endl;
xiaobai.zhuangtai=1;}}

geometry_msgs::msg::Twist huifu;
huifu.linear.x=xiaobai.speed;
huifu.angular.z=xiaobai.turn;
fasong->publish(huifu);
}


int main(int a,char** b)
{rclcpp::init(a,b);
    auto node=rclcpp::Node::make_shared("jiedian");
    fasong=node->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel",
        10
    );
    auto subscriber=node->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        10,
        jieshou
    );
std::cout<<"jiedian已启动，正在等待 Gazebo 激光雷达 /scan..."<<std::endl;
rclcpp::spin(node);
fasong.reset();
    rclcpp::shutdown();
return 0;
}








