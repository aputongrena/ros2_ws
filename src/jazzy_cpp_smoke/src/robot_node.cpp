#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <turtlesim/msg/pose.hpp>

class Robot
{public:
double speed=0;
double turn=0;};

Robot xiaobai;
rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr fasong;

void jieshou(const turtlesim::msg::Pose &xiaoxi)
{if(xiaoxi.x<2||xiaoxi.x>9||xiaoxi.y<2||xiaoxi.y>9)
{xiaobai.speed=1.5;
xiaobai.turn=1.2;
std::cout<<"靠近墙壁！x="<<xiaoxi.x<<" y="<<xiaoxi.y<<"，自动拐弯"<<std::endl;
}

else
{xiaobai.speed=2;
    xiaobai.turn=0;
std::cout<<"安全巡逻中 x="<<xiaoxi.x<<" y="<<xiaoxi.y<<std::endl;}


geometry_msgs::msg::Twist huifu;
huifu.linear.x=xiaobai.speed;
huifu.angular.z=xiaobai.turn;
fasong->publish(huifu);
}


int main(int a,char** b)
{rclcpp::init(a,b);
    auto node=rclcpp::Node::make_shared("jiedian");
    fasong=node->create_publisher<geometry_msgs::msg::Twist>(
        "/turtle1/cmd_vel",
        10
    );
    auto subscriber=node->create_subscription<turtlesim::msg::Pose>(
        "/turtle1/pose",
        10,
        jieshou
    );
std::cout<<"jiedian已启动，自动防撞墙巡逻开始..."<<std::endl;
rclcpp::spin(node);
fasong.reset();
    rclcpp::shutdown();
return 0;
}








