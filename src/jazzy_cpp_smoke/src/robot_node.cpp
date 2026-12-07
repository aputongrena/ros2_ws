#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

class Robot
{public:
double speed=0;
double turn=0;};

Robot xiaobai;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr fasong;

void jieshou(const nav_msgs::msg::Odometry &xiaoxi)
{double x=xiaoxi.pose.pose.position.x;
    if(x<3.0)
{xiaobai.speed=0.5;
    xiaobai.turn=0.0;
std::cout<<"小白前进中，已行驶 x="<<x<<" 米"<<std::endl;}
    
    else
{xiaobai.speed=0;
    xiaobai.turn=0;
std::cout<<"已到达 3 米目标点！x="<<x<<" 米，自动刹停"<<std::endl;}    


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
    auto subscriber=node->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        10,
        jieshou
    );
std::cout<<"jiedian已启动，正在等待 Gazebo 里程计 /odom..."<<std::endl;
rclcpp::spin(node);
fasong.reset();
    rclcpp::shutdown();
return 0;
}








