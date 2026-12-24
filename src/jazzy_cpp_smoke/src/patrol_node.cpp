#include <iostream>
#include <vector>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

using Nav=nav2_msgs::action::NavigateToPose;

struct Point
{double x;
double y;};

int main(int a,char** b)
{rclcpp::init(a,b);
auto jiedian=rclcpp::Node::make_shared("patrol_node");
auto kehu=rclcpp_action::create_client<Nav>(
jiedian,
"navigate_to_pose"
);

while(!kehu->wait_for_action_server(std::chrono::seconds(2)))
{std::cout<<"正在等待 Nav2 导航服务上线..."<<std::endl;}

std::vector<Point> luxian={{2.0,2.5},{-1.5,3.0},{0.0,-2.5},{0.0,0.0}};

for(int i=0;i<(int)luxian.size();i++)
{Nav::Goal mubiao;
mubiao.pose.header.frame_id="map";
mubiao.pose.header.stamp=jiedian->now();
mubiao.pose.pose.position.x=luxian[i].x;
mubiao.pose.pose.position.y=luxian[i].y;
mubiao.pose.pose.orientation.w=1.0;

std::cout<<"出发前往第 "<<i+1<<" 个巡逻点..."<<std::endl;
auto fa=kehu->async_send_goal(mubiao);
rclcpp::spin_until_future_complete(jiedian,fa);
auto jieshou_qi=fa.get();
if(!jieshou_qi)
{std::cout<<"目标点被 Nav2 拒绝了！"<<std::endl;
continue;}

auto jieguo=kehu->async_get_result(jieshou_qi);
rclcpp::spin_until_future_complete(jiedian,jieguo);
std::cout<<"已到达第 "<<i+1<<" 个巡逻点！"<<std::endl;}

std::cout<<"全部巡逻任务完成！"<<std::endl;
rclcpp::shutdown();
return 0;}
