/**
* @file echoN_server1_client1.cpp
* @brief
* Based upon TEST_CASE("send/recv TCP/IPv4 many connections")
* in https://github.com/andreasbuhr/cppcoro/blob/main/test/socket_tests.cpp
*
* @author Johan Vanslembrouck
*/

#include <cppcoro/io_service.hpp>
#include <cppcoro/net/socket.hpp>
#include <cppcoro/task.hpp>
#include <cppcoro/on_scope_exit.hpp>
#include <cppcoro/cancellation_source.hpp>
#include <cppcoro/async_scope.hpp>

#include <corolib/async_task.h>
#include <corolib/when_all.h>

#include "../examples-cc/check.hpp"

#include "addressfile.hpp"
#include "cppcoro_wrapper.hpp"

using namespace cppcoro;
using namespace cppcoro::net;

using namespace corolib;

#if USE_LAZY_START_TASKS
#define task async_ltask
#else
#define task async_task
#endif

task<void> receive(socket sock_)
{
    std::uint8_t buffer[100];
    std::uint64_t totalBytesReceived = 0;
    std::size_t bytesReceived;

    socket_wrapper sock(sock_);
    do
    {
        bytesReceived = co_await sock.recv(buffer, sizeof(buffer));
        for (std::size_t i = 0; i < bytesReceived; ++i)
        {
            std::uint64_t byteIndex = totalBytesReceived + i;
            std::uint8_t expectedByte = 'a' + (byteIndex % 26);
            CHECK(buffer[i] == expectedByte);
        }

        totalBytesReceived += bytesReceived;
    } while (bytesReceived > 0);

    CHECK(totalBytesReceived == 1000);
    std::cout << "Received " << totalBytesReceived << " bytes\n";
}

task<void> send(socket sock_)
{
    std::uint8_t buffer[100];

    socket_wrapper sock(sock_);
    for (std::uint64_t i = 0; i < 1000; i += sizeof(buffer))
    {
        for (std::size_t j = 0; j < sizeof(buffer); ++j)
        {
            buffer[j] = 'a' + ((i + j) % 26);
        }

        std::size_t bytesSent = 0;
        do
        {
            bytesSent += co_await sock.send(buffer + bytesSent, sizeof(buffer) - bytesSent);
        } while (bytesSent < sizeof(buffer));
    }

    sock.close_send();
}

task<void> echoClient(io_service& ioSvc, ipv4_endpoint& serverAddress)
{
    auto connectingSocket_ = socket::create_tcpv4(ioSvc);

    connectingSocket_.bind(ipv4_endpoint{});

    socket_wrapper connectingSocket(connectingSocket_);
    co_await connectingSocket.connect(serverAddress);

    task<void> cl = send(connectingSocket_);
    task<void> rc = receive(connectingSocket_);
    co_await when_all(cl, rc);

    co_await connectingSocket.disconnect();
};

task<void> manyEchoClients(io_service& ioSvc, ipv4_endpoint& serverAddress, cancellation_source& canceller, int count)
{
    auto shutdownServerOnExit = on_scope_exit([&]
    {
        canceller.request_cancellation();
    });

    std::vector<task<void>> clientTasks;
    clientTasks.reserve(count);

    for (int i = 0; i < count; ++i)
    {
        clientTasks.emplace_back(echoClient(ioSvc, serverAddress));
    }
    
    co_await when_all(clientTasks);
};

task<void> task1(io_service& ioSvc, ipv4_endpoint& serverAddress, cancellation_source& canceller, int count)
{
    auto stopOnExit = on_scope_exit([&] { ioSvc.stop(); });
    co_await manyEchoClients(ioSvc, serverAddress, canceller, count);
    co_return;
}

task<void> task2(io_service& ioSvc)
{
    ioSvc.process_events();
    co_return;
}

//TEST_CASE("send/recv TCP/IPv4 many connections")
task<void> mainflow()
{
    io_service ioSvc;

    std::string serverAddressStr = readServerAddress();
    std::optional<ipv4_endpoint> serverAddressAux = cppcoro::net::ipv4_endpoint::from_string(serverAddressStr);
    ipv4_endpoint serverAddress = *serverAddressAux;

	cancellation_source canceller;

    task<void> t1 = task1(ioSvc, serverAddress, canceller, 20);
    task<void> t2 = task2(ioSvc);
    co_await when_all(t1, t2);
    co_return;
}

void mainflow1()
{
    task<void> t = mainflow();
    t.start();
    t.wait();
}

int main()
{
    set_print_level(0x01);      // Use 0x03 to follow the flow in corolib
    mainflow1();
    return 0;
}
