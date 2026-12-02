// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// pas_scene_loader — load the generated AirStack scene into a running Project
// AirSim server, report the server's build, and exit (0 = loaded).
//
// Kept separate from pas_ros_bridge on purpose: the bridge can then restart
// without reloading the scene, and a reload (which rewinds the steppable
// clock to 0 and forces a PX4 restart) only ever happens through this tool.
//
// Usage: pas_scene_loader --scene FILE [--host H] [--port-topics P]
//                         [--port-services P] [--retries N]
#include <ProjectAirsimClient/ProjectAirsimClient.h>
#include <ProjectAirSimMessage/response_message.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <memory>
#include <string>
#include <thread>

namespace pasc = microsoft::projectairsim::client;

int main(int argc, char** argv) {
  std::string scene, host = "127.0.0.1";
  unsigned port_topics = 8989, port_services = 8990;
  int retries = 30;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::cerr << "pas_scene_loader: missing value for " << k << "\n";
        std::exit(2);
      }
      return argv[++i];
    };
    if (k == "--scene") scene = next();
    else if (k == "--host") host = next();
    else if (k == "--port-topics") port_topics = static_cast<unsigned>(std::stoul(next()));
    else if (k == "--port-services") port_services = static_cast<unsigned>(std::stoul(next()));
    else if (k == "--retries") retries = std::stoi(next());
    else {
      std::cerr << "pas_scene_loader: unknown argument " << k << "\n";
      return 2;
    }
  }
  if (scene.empty() || !std::filesystem::exists(scene)) {
    std::cerr << "pas_scene_loader: --scene FILE is required and must exist (got '" << scene
              << "')\n";
    return 2;
  }

  auto client = std::make_shared<pasc::Client>();
  pasc::Status status = pasc::Status::Failed;
  for (int attempt = 0; attempt <= retries; ++attempt) {
    status = client->Connect(host, port_topics, port_services);
    if (status == pasc::Status::OK) break;
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  if (status != pasc::Status::OK) {
    std::cerr << "pas_scene_loader: cannot connect to " << host << ":" << port_topics << "/"
              << port_services << "\n";
    return 1;
  }
  std::string server_hash = "unknown";
  client->GetBuildCommitHash(&server_hash);
  std::cout << "pas_scene_loader: server build " << server_hash << ", client "
            << pasc::Client::GetVersion() << std::endl;

  // The generated scene has every robot-config inlined, so it is sent as-is
  // with RequestLoadScene; unlike World::Initialize this surfaces the
  // server's reason when it rejects the scene.
  std::ifstream in(scene);
  std::stringstream buf;
  buf << in.rdbuf();
  pasc::Message response;
  status = client->RequestLoadScene(buf.str(), &response);
  std::string reason;
  if (status == pasc::Status::OK || status == pasc::Status::RejectedByServer) {
    microsoft::projectairsim::ResponseMessage reply;
    reply.Deserialize(response);
    if (reply.GetErrorCode() != 0) {
      reason = reply.GetResult().dump();
      status = pasc::Status::RejectedByServer;
    }
  }
  if (status != pasc::Status::OK) {
    std::cerr << "pas_scene_loader: loading " << scene << " failed (status "
              << static_cast<int>(status) << ")" << (reason.empty() ? "" : ": " + reason)
              << "\n";
    client->Disconnect();
    return 1;
  }
  std::cout << "pas_scene_loader: loaded " << scene << std::endl;
  // Disconnect: the topic socket admits one client, and the bridge needs it.
  client->Disconnect();
  return 0;
}
