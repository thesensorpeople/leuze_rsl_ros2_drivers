// Copyright 2019 Fraunhofer Institute for Manufacturing Engineering and Automation (IPA)
// Copyright 2019 Leuze electronic GmbH + Co. KG
// Licensed under the Apache License, Version 2.0

#include "rclcpp/rclcpp.hpp"

#if defined(RSL200)
  #include "leuze_rsl_driver/rsl200_interface.hpp"
#elif defined(RSL400)
  #include "leuze_rsl_driver/rsl400_interface.hpp"
#endif

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (argc < 4) {
    std::cerr << "Not enough arguments!" << std::endl;
  }
  std::string address = argv[1];
  std::string port = argv[2];
  std::string topic = argv[3];

  std::string bind_ip = "0.0.0.0";
  std::string scanner_port = "0";
  auto args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() > 4) {
    bind_ip = args[4];
  }
  if (args.size() > 5) {
    scanner_port = args[5];
  }

  std::cout << "address: " << address << std::endl;
  std::cout << "port: " << port << std::endl;
  std::cout << "topic: " << topic << std::endl;
  std::cout << "bind_ip: " << bind_ip << std::endl;
  std::cout << "scanner_port: " << scanner_port << std::endl;

  #if defined(RSL200)
  auto node = std::make_shared<RSL200Interface>(address, port, topic, bind_ip, scanner_port);
  #elif defined(RSL400)
  auto node = std::make_shared<RSL400Interface>(address, port, topic, bind_ip, scanner_port);
  #endif

  node->connect();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
