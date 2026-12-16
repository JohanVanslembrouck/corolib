/**
* @file echo_server2_client2.cpp
* @brief
* Based upon ../examples-cc/echo_server2_client2.cpp
* 
* @author Johan Vanslembrouck
*/

#include <cppcoro/io_service.hpp>
#include <cppcoro/net/ipv4_endpoint.hpp>
#include <cppcoro/net/socket.hpp>
#include <cppcoro/on_scope_exit.hpp>

#include <corolib/async_task.h>
#include <corolib/when_all.h>

#include "../examples-cc/check.hpp"

#include "cppcoro_wrapper.hpp"

using namespace cppcoro;
using namespace cppcoro::net;

using namespace corolib;

#if USE_LAZY_START_TASKS
#define task async_ltask
#else
#define task async_task
#endif

task<int> echoServer(io_service& ioSvc, socket& listeningSocket)
{
    auto acceptingSocket_ = socket::create_tcpv4(ioSvc);

    socket_wrapper listeningSocketWr(listeningSocket);
    co_await listeningSocketWr.accept(acceptingSocket_);

    socket_wrapper acceptingSocket(acceptingSocket_);

    std::uint8_t buffer[64];
    std::size_t bytesReceived;
    do
    {
        bytesReceived = co_await acceptingSocket.recv(buffer, sizeof(buffer));
        if (bytesReceived > 0)
        {
            std::size_t bytesSent = 0;
            do
            {
                bytesSent +=
                    co_await acceptingSocket.send(
                        buffer + bytesSent,
                        bytesReceived - bytesSent);
            } while (bytesSent < bytesReceived);
        }
    } while (bytesReceived > 0);

    acceptingSocket.close_send();

    co_await acceptingSocket.disconnect();

    co_return 0;
}

task<int> receive(socket sock_)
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
    } while (bytesReceived > 0 && totalBytesReceived < 1000);

    CHECK(totalBytesReceived == 1000);
    std::cout << "Received " << totalBytesReceived << " bytes\n";

    co_return 0;
}

task<int> send(socket sock_)
{
    std::uint8_t buffer[100];
    std::size_t totalBytesSent = 0;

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
            bytesSent +=
                co_await sock.send(buffer + bytesSent, sizeof(buffer) - bytesSent);
            totalBytesSent += bytesSent;
        } while (bytesSent < sizeof(buffer));
    }

    sock.close_send();

    co_return 0;
};

task<int> echoClient(io_service& ioSvc, socket& listeningSocket)
{
    auto connectingSocket_ = socket::create_tcpv4(ioSvc);
    connectingSocket_.bind(ipv4_endpoint{});
    socket_wrapper connectingSocket(connectingSocket_);

    co_await connectingSocket.connect(listeningSocket.local_endpoint());

    task<int> cl = send(connectingSocket_);
    task<int> rc = receive(connectingSocket_);
    co_await when_all(cl, rc);

    co_await connectingSocket.disconnect();

    co_return 0;
}

task<int> task1(io_service& ioSvc, socket& listeningSocket)
{
    auto stopOnExit = on_scope_exit([&] { ioSvc.stop(); });

    task<int> sr = echoServer(ioSvc, listeningSocket);
    task<int> cl = echoClient(ioSvc, listeningSocket);
    co_await when_all(sr, cl);
    co_return 0;
}

task<int> task2(io_service& ioSvc)
{
    ioSvc.process_events();
    co_return 0;
}

task<void> mainflow()
{
    io_service ioSvc;

    auto listeningSocket = socket::create_tcpv4(ioSvc);

    listeningSocket.bind(ipv4_endpoint{ ipv4_address::loopback(), 0 });
    listeningSocket.listen(3);

    task<int> t1 = task1(ioSvc, listeningSocket);
    task<int> t2 = task2(ioSvc);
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
