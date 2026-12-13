// Copyright 2024 FZI Forschungszentrum Informatik
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

/*!\file udp_server.cpp
 *
 * \author  Robert Wilbrandt wilbrandt@fzi.de
 * \date    2024-08-30
 */
#include "kuka_rsi_driver/udp_server.h"

#include <arpa/inet.h>
#include <fmt/format.h>
#include <netinet/in.h>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iostream>

namespace kuka_rsi_driver {

UdpServer::UdpServer(const std::string& address,
                     unsigned short port,
                     std::chrono::milliseconds timeout)
  : m_timeout{timeout}
{
  // Create socket
  if (m_socket_fd = socket(AF_INET, SOCK_DGRAM, 0); m_socket_fd == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Could not open socket: {}", strerror(error))};
  }

  // Let the kernel timestamp incoming packets
  const int enable = 1;
  if (setsockopt(m_socket_fd, SOL_SOCKET, SO_TIMESTAMPNS, &enable, sizeof(enable)) == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Could not enable timestamping: {}", strerror(error))};
  }

  // Bind server address to socket
  struct sockaddr_in serveraddr;
  std::memset(&serveraddr, 0, sizeof(serveraddr));
  serveraddr.sin_family      = AF_INET;
  serveraddr.sin_addr.s_addr = inet_addr(address.c_str());
  serveraddr.sin_port        = htons(port);
  if (serveraddr.sin_addr.s_addr == INADDR_NONE)
  {
    throw std::runtime_error{fmt::format("Invalid host address '{}'", address)};
  }

  if (bind(m_socket_fd, reinterpret_cast<struct sockaddr*>(&serveraddr), sizeof(serveraddr)) == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Could not bind address to socket: {}", strerror(error))};
  }

  // Create epoll fd
  if (m_epoll_fd = epoll_create(1); m_epoll_fd == -1)
  {
    int error = errno;
    throw std::runtime_error{
      fmt::format("Could not create epoll file descriptor: {}", strerror(error))};
  }

  // Set up epoll events
  struct epoll_event epoll_ev;
  epoll_ev.events = EPOLLIN;
  if (epoll_ctl(m_epoll_fd, EPOLL_CTL_ADD, m_socket_fd, &epoll_ev) == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Could not add epoll event: {}", strerror(error))};
  }

  // Create buffer space for epoll events
  m_epoll_events.resize(sizeof(struct epoll_event));
}

UdpServer::~UdpServer()
{
  if (m_epoll_fd >= 0)
  {
    close(m_epoll_fd);
  }

  if (m_socket_fd >= 0)
  {
    close(m_socket_fd);
  }
}

std::optional<UdpServer::Packet> UdpServer::receive(std::span<std::byte> target)
{
  if (int wait_ret = epoll_wait(m_epoll_fd,
                                reinterpret_cast<struct epoll_event*>(&m_epoll_events[0]),
                                1,
                                m_timeout.count());
      wait_ret == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Error waiting for event: {}", strerror(error))};
  }
  else if (wait_ret > 0)
  {
    struct iovec iov
    {
      target.data(), target.size()
    };
    alignas(struct cmsghdr) char control[CMSG_SPACE(sizeof(struct timespec))];

    struct msghdr msg
    {
    };
    msg.msg_name       = &m_client_addr;
    msg.msg_namelen    = sizeof(m_client_addr);
    msg.msg_iov        = &iov;
    msg.msg_iovlen     = 1;
    msg.msg_control    = control;
    msg.msg_controllen = sizeof(control);

    if (const auto recv_ret = recvmsg(m_socket_fd, &msg, MSG_DONTWAIT); recv_ret == -1)
    {
      int error = errno;

      if ((error == EAGAIN) || (error == EWOULDBLOCK))
      {
        return std::nullopt;
      }

      throw std::runtime_error{fmt::format("Could not read from socket: {}", strerror(error))};
    }
    else if (recv_ret > 0)
    {
      m_client_addr_len = msg.msg_namelen;
      return Packet{static_cast<std::size_t>(recv_ret), packetReceiveTime(msg)};
    }
  }

  return std::nullopt;
}

void UdpServer::send(std::span<const std::byte> data)
{
  if (const auto ret = sendto(m_socket_fd,
                              &data[0],
                              data.size(),
                              0,
                              reinterpret_cast<struct sockaddr*>(&m_client_addr),
                              m_client_addr_len);
      ret == -1)
  {
    int error = errno;
    throw std::runtime_error{fmt::format("Could not send packet: {}", strerror(error))};
  }
  else if (static_cast<std::size_t>(ret) != data.size())
  {
    throw std::runtime_error{fmt::format("Only sent {} of {} bytes", ret, data.size())};
  }
}

std::chrono::steady_clock::time_point UdpServer::packetReceiveTime(struct msghdr& msg)
{
  using namespace std::chrono;

  for (auto* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg))
  {
    if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMPNS)
    {
      struct timespec ts;
      std::memcpy(&ts, CMSG_DATA(cmsg), sizeof(ts));

      // This uses system_clock and needs to be converted to steady_clock to make sure clock steps
      // (e.g. NTP) don't disrupt the driver.
      const system_clock::time_point stamp{seconds{ts.tv_sec} + nanoseconds{ts.tv_nsec}};
      const auto steady_now = steady_clock::now();
      const auto age        = system_clock::now() - stamp;

      // Sanity check: Make sure there was no system clock step after the packet arrived
      if (age < 0ms || age > 100ms)
      {
        return steady_now;
      }

      return steady_now - age;
    }
  }

  throw std::runtime_error{"Received packet without kernel timestamp"};
}

} // namespace kuka_rsi_driver
