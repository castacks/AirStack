// Offline only. Synthetic parameter services/state; never a flight/control client.
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <class_loader/class_loader.hpp>
#include <robot_interface/robot_interface.hpp>
#include <thread>
#include <iostream>
#include <atomic>
#include <rcl/client.h>
#include "matched.h"
using Get=rcl_interfaces::srv::GetParameters;using Set=rcl_interfaces::srv::SetParameters;
int main(int argc,char **argv){
 if(!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID"))!="197")return 90;
 if(!std::getenv("ROS_LOCALHOST_ONLY") || std::string(std::getenv("ROS_LOCALHOST_ONLY"))!="1")return 91;
 rclcpp::init(argc,argv);std::string mode=argv[1],test=std::getenv("FIXTURE_CASE")?std::getenv("FIXTURE_CASE"):"healthy";
 double duration=std::getenv("FIXTURE_DURATION")?std::stod(std::getenv("FIXTURE_DURATION")):3.0;
 if(mode=="raw"){
  auto n=std::make_shared<rclcpp::Node>("r37_raw","/robot_1/interface",rclcpp::NodeOptions().start_parameter_services(false));
  auto client=n->create_client<Get>("/robot_1/interface/mavros/setpoint_raw/get_parameters");
  if(!client->wait_for_service(std::chrono::seconds(2)))return 92;
  auto request=std::make_shared<Get::Request>();request->names={"thrust_scaling"};
  auto f=client->async_send_request(request);
  rrm_native_event(RRM_ASYNC_RETURN,client->get_client_handle().get(),f.request_id,1,0,0,0,0);
  if(test=="legacy"){
   auto response=std::make_shared<Get::Response>();auto h=std::make_shared<rmw_request_id_t>();bool got=false;
   for(int i=0;i<200;++i){auto rc=rcl_take_response(client->get_client_handle().get(),h.get(),response.get());if(rc==RCL_RET_OK){client->handle_response(h,response);got=true;break;}std::this_thread::sleep_for(std::chrono::milliseconds(5));}
   if(!got || f.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready)return 93;
  }else{
   auto second=client->async_send_request(request);rrm_native_event(RRM_ASYNC_RETURN,client->get_client_handle().get(),second.request_id,2,0,0,0,0);
   rclcpp::executors::MultiThreadedExecutor x(rclcpp::ExecutorOptions(),4);x.add_node(n);std::thread t([&]{x.spin();});
   auto a=f.wait_for(std::chrono::seconds(2));auto b=second.wait_for(std::chrono::seconds(2));x.cancel();t.join();x.remove_node(n);
   if(a!=std::future_status::ready || b!=std::future_status::ready)return 94;
  }
  std::cout<<"{\"mode\":\"raw\",\"case\":\""<<test<<"\",\"ready\":1}\n";client.reset();n.reset();rclcpp::shutdown();return 0;
 }

 rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(),4);
 std::shared_ptr<rclcpp::Node> node;
 std::unique_ptr<class_loader::ClassLoader> loader;
 std::shared_ptr<robot_interface::RobotInterface> plugin;
 rclcpp::Service<Get>::SharedPtr get; rclcpp::Service<Set>::SharedPtr set;
 rclcpp::Publisher<mavros_msgs::msg::State>::SharedPtr state;
 rclcpp::Publisher<mavros_msgs::msg::ExtendedState>::SharedPtr ground;
 rclcpp::TimerBase::SharedPtr timer;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status;
 std::atomic<int> gets{0},sets{0},ready{0},failed{0};
 std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
 if(mode=="server"){
  node=std::make_shared<rclcpp::Node>("setpoint_raw","/robot_1/interface/mavros",rclcpp::NodeOptions().start_parameter_services(test=="native_parameter_server"));
  if(test=="native_parameter_server")node->declare_parameter<double>("thrust_scaling",1.0);
  groups.push_back(node->create_callback_group(rclcpp::CallbackGroupType::Reentrant));
  if(test!="native_parameter_server"){
  set=node->create_service<Set>("~/set_parameters",[&](Set::Request::SharedPtr req,Set::Response::SharedPtr res){
   if(req->parameters.size()!=1 || req->parameters[0].name!="thrust_scaling" || req->parameters[0].value.type!=3 || req->parameters[0].value.double_value!=1.0)std::abort();
   ++sets;rcl_interfaces::msg::SetParametersResult result;result.successful=test!="set_failure";res->results={result};
  },rmw_qos_profile_services_default,groups[0]);
  if(test=="missing"){
   // Deliberately no response in the offline fixture only.
   get=node->create_service<Get>("~/get_parameters",[&](const std::shared_ptr<rmw_request_id_t>,const Get::Request::SharedPtr){++gets;},rmw_qos_profile_services_default,groups[0]);
  }else{
   get=node->create_service<Get>("~/get_parameters",[&](std::shared_ptr<rmw_request_id_t> header,Get::Request::SharedPtr req,Get::Response::SharedPtr res){
    if(req->names!=std::vector<std::string>{"thrust_scaling"})std::abort();int number=++gets;
    if(test=="reordered" && number==1)std::this_thread::sleep_for(std::chrono::milliseconds(120));
    if(test=="delayed" || (test=="periodic_timeout" && number==2))std::this_thread::sleep_for(std::chrono::milliseconds(330));
    rcl_interfaces::msg::ParameterValue v;v.type=test=="wrong_type"?2:3;v.integer_value=1;v.double_value=test=="wrong_value"?.5:1.0;res->values={v};
    if(test=="duplicate")get->send_response(*header,*res);
   },rmw_qos_profile_services_default,groups[0]);
  }
  }
  state=node->create_publisher<mavros_msgs::msg::State>("/robot_1/interface/mavros/state",10);
  ground=node->create_publisher<mavros_msgs::msg::ExtendedState>("/robot_1/interface/mavros/extended_state",10);
  timer=node->create_wall_timer(std::chrono::milliseconds(25),[&]{mavros_msgs::msg::State s;s.connected=true;s.armed=false;state->publish(s);mavros_msgs::msg::ExtendedState g;g.landed_state=1;ground->publish(g);});
 }else{
  loader=std::make_unique<class_loader::ClassLoader>(argv[2]);plugin=loader->createInstance<robot_interface::RobotInterface>("mavros_interface::MAVROSInterface");node=plugin;
  status=node->create_subscription<std_msgs::msg::String>("actuation_status",10,[&](std_msgs::msg::String::ConstSharedPtr msg){if(msg->data=="READY")++ready;if(msg->data=="STARTUP_NOT_VERIFIED")++failed;});
 }
 exec.add_node(node);std::thread spin([&]{exec.spin();});std::this_thread::sleep_for(std::chrono::duration<double>(duration));exec.cancel();spin.join();exec.remove_node(node);
 std::cout<<"{\"mode\":\""<<mode<<"\",\"case\":\""<<test<<"\",\"gets\":"<<gets<<",\"sets\":"<<sets<<",\"ready\":"<<ready<<",\"startup_failed\":"<<failed<<"}\n";
 timer.reset();get.reset();set.reset();status.reset();state.reset();ground.reset();node.reset();plugin.reset();loader.reset();rclcpp::shutdown();return 0;
}
