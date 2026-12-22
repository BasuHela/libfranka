// Copyright (c) 2026 Franka Robotics GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <Poco/Net/ServerSocket.h>
#include <Poco/Net/SocketAddress.h>
#include <Poco/Net/StreamSocket.h>

#include <franka/exception.h>
#include <research_interface/robot/service_traits.h>
#include <research_interface/robot/service_types.h>

#include "network.h"

using namespace std::chrono_literals;

using franka::Network;
using franka::ProtocolException;

using research_interface::robot::Connect;
using research_interface::robot::GetRobotModel;

namespace {

constexpr uint32_t kHeaderSize = sizeof(Connect::Header);
constexpr uint32_t kConnectResponseSize = sizeof(Connect::Message<Connect::Response>);

// Plays the robot side of the TCP connection, so that arbitrary bytes can be sent as a response.
class NetworkTest : public ::testing::Test {
 protected:
  NetworkTest()
      : server_(Poco::Net::SocketAddress("127.0.0.1", 0)),
        network_("127.0.0.1", server_.address().port()),
        robot_(server_.acceptConnection()) {}

  // Sends a header that declares declared_size bytes, followed by the payload.
  template <typename T>
  void respond(uint32_t command_id, uint32_t declared_size, const std::vector<uint8_t>& payload) {
    typename T::Header header(T::kCommand, command_id, declared_size);
    std::vector<uint8_t> bytes(sizeof(header) + payload.size());
    std::memcpy(bytes.data(), &header, sizeof(header));
    std::copy(payload.cbegin(), payload.cend(), bytes.begin() + sizeof(header));
    robot_.sendBytes(bytes.data(), static_cast<int>(bytes.size()));
  }

  // Polls like the control loop does. Returns false if there is no response after two seconds.
  bool receiveConnectResponse(uint32_t command_id, uint16_t* version = nullptr) {
    for (int i = 0; i < 2000; i++) {
      if (network_.tcpReceiveResponse<Connect>(command_id, [=](const Connect::Response& response) {
            if (version != nullptr) {
              *version = response.version;
            }
          })) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  static std::vector<uint8_t> connectPayload() {
    Connect::Response response(Connect::Status::kSuccess);
    std::vector<uint8_t> payload(sizeof(response));
    std::memcpy(payload.data(), &response, sizeof(response));
    return payload;
  }

  Poco::Net::ServerSocket server_;
  Network network_;
  Poco::Net::StreamSocket robot_;
};

}  // anonymous namespace

TEST_F(NetworkTest, ReceivesCompleteResponse) {
  uint32_t command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kConnectResponseSize, connectPayload());
  EXPECT_EQ(research_interface::robot::kVersion,
            network_.tcpBlockingReceiveResponse<Connect>(command_id).version);

  uint16_t version = 0;
  command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kConnectResponseSize, connectPayload());
  EXPECT_TRUE(receiveConnectResponse(command_id, &version));
  EXPECT_EQ(research_interface::robot::kVersion, version);
}

TEST_F(NetworkTest, KeepsDataAfterFixedSizeResponse) {
  const std::vector<uint8_t> extra_data{1, 2, 3};
  std::vector<uint8_t> payload = connectPayload();
  payload.insert(payload.end(), extra_data.cbegin(), extra_data.cend());

  uint32_t command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kHeaderSize + payload.size(), payload);

  std::vector<uint8_t> received_data;
  network_.tcpBlockingReceiveResponse<Connect>(command_id, &received_data);
  EXPECT_EQ(extra_data, received_data);
}

TEST_F(NetworkTest, BlockingReceiveThrowsOnShortResponse) {
  uint32_t command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kHeaderSize, {});
  EXPECT_THROW(network_.tcpBlockingReceiveResponse<Connect>(command_id), ProtocolException);

  std::vector<uint8_t> payload = connectPayload();
  payload.pop_back();
  command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kHeaderSize + payload.size(), payload);
  EXPECT_THROW(network_.tcpBlockingReceiveResponse<Connect>(command_id), ProtocolException);
}

TEST_F(NetworkTest, ReceiveThrowsOnceOnShortResponse) {
  uint32_t command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kHeaderSize, {});
  EXPECT_THROW(receiveConnectResponse(command_id), ProtocolException);

  // The response is dropped, so that cancelMotion() can still finish after the first exception.
  EXPECT_FALSE(network_.tcpReceiveResponse<Connect>(command_id, [](const auto&) {}));
}

TEST_F(NetworkTest, ReceiveThrowsOnInvalidDeclaredSize) {
  uint32_t command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, kHeaderSize - 1, {});
  EXPECT_THROW(receiveConnectResponse(command_id), ProtocolException);

  // Must be rejected from the header alone, without allocating memory or waiting for the payload.
  command_id = network_.tcpSendRequest<Connect>(network_.udpPort());
  respond<Connect>(command_id, std::numeric_limits<uint32_t>::max(), {});
  EXPECT_THROW(receiveConnectResponse(command_id), ProtocolException);
}

TEST_F(NetworkTest, ReceivesLargeRobotModel) {
  const std::string robot_model(1024 * 1024, 'x');
  std::vector<uint8_t> payload =
      GetRobotModel::Response(GetRobotModel::Status::kSuccess, robot_model).serialize();

  uint32_t command_id = network_.tcpSendRequest<GetRobotModel>();
  std::thread robot(
      [&]() { respond<GetRobotModel>(command_id, kHeaderSize + payload.size(), payload); });
  auto response = network_.tcpBlockingReceiveResponse<GetRobotModel>(command_id);
  robot.join();

  EXPECT_EQ(GetRobotModel::Status::kSuccess, response.status);
  EXPECT_EQ(robot_model, response.robot_model);
}

TEST_F(NetworkTest, ThrowsOnRobotModelWithoutStatus) {
  uint32_t command_id = network_.tcpSendRequest<GetRobotModel>();
  respond<GetRobotModel>(command_id, kHeaderSize, {});
  EXPECT_THROW(network_.tcpBlockingReceiveResponse<GetRobotModel>(command_id), ProtocolException);
}
