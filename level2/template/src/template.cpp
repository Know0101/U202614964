#include <template.h>
#include <clocale>
#include <cstdlib>
#include <iostream>
using std::cout;
using std::endl;

// 全局变量定义
int mission_num = 0;
float if_debug = 0;
float err_max = 0.2;

// ===== 绕圈任务参数（由 YAML 覆盖）=====
double circle_center_x = 3.0;
double circle_center_y = 0.0;
double circle_radius = 2.0;
int circle_segments = 12;

// ===== 绕圈任务运行状态 =====
int circle_k = 0;
double circle_theta_start = 0.0;

void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  std::cout << "circle_center: (" << circle_center_x << ", " << circle_center_y << ")" << std::endl;
  std::cout << "circle_radius: " << circle_radius << std::endl;
  std::cout << "circle_segments: " << circle_segments << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}

int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取
  nh.param<float>("err_max", err_max, 0);
  nh.param<float>("if_debug", if_debug, 0);
  nh.param<double>("circle_center_x", circle_center_x, 3.0);
  nh.param<double>("circle_center_y", circle_center_y, 0.0);
  nh.param<double>("circle_radius", circle_radius, 2.0);
  nh.param<int>("circle_segments", circle_segments, 12);
  print_param();

  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }

  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if(if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }

    // 当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 1;
        last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max);
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);

    switch (mission_num)
    {
      // mission1: 起飞
      case 1:
        if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
        {
          if(lib_time_record_func(1.0, ros::Time::now()))
          {
            mission_num = 2;
            last_request = ros::Time::now();
          }
        }
        else if(ros::Time::now() - last_request >= ros::Duration(3.0))
        {
          mission_num = 2;
          last_request = ros::Time::now();
          lib_time_init_flag = true;
        }
        break;

      // 飞到圆周起点：从圆心指向原点的方向上、半径为 R 的那个点
      case 2:
      {
        circle_theta_start = atan2(0.0 - circle_center_y, 0.0 - circle_center_x);
        double start_x = circle_center_x + circle_radius * cos(circle_theta_start);
        double start_y = circle_center_y + circle_radius * sin(circle_theta_start);
        if (mission_pos_cruise(start_x, start_y, ALTITUDE, yaw, err_max))
        {
          circle_k = 0;
          mission_num = 3;
          last_request = ros::Time::now();
        }
        break;
      }

      // 绕圈：依次飞 N 个圆周航点，飞完 N 段即一整圈
      case 3:
      {
        if (circle_k >= circle_segments)
        {
          ROS_INFO("circle mission done, total %d segments", circle_segments);
          mission_num = 4;
          last_request = ros::Time::now();
          break;
        }
        double theta = circle_theta_start + circle_k * 2.0 * M_PI / circle_segments;
        double tx = circle_center_x + circle_radius * cos(theta);
        double ty = circle_center_y + circle_radius * sin(theta);
        if (mission_pos_cruise(tx, ty, ALTITUDE, yaw, err_max))
        {
          circle_k++;
          ROS_INFO("waypoint %d/%d reached", circle_k, circle_segments);
        }
        break;
      }

      // 悬停
      case 4:
        if(hover(3.0))
        {
          mission_num = 5;
          last_request = ros::Time::now();
        }
        break;

      // 降落
      case 5:
        if(precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
    }

    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();

    if(mission_num == -1)
    {
      exit(0);
    }
  }
  return 0;
}
