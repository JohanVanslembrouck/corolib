/**
* @file echo_server2.cpp
* @brief
* Based upon ../examples-cc/echo_server2.cpp
* 
* @author Johan Vanslembrouck
*/

#include <cppcoro/io_service.hpp>
#include <cppcoro/net/ipv4_endpoint.hpp>
#include <cppcoro/net/socket.hpp>
#include <cppcoro/on_scope_exit.hpp>

#include <corolib/async_task.h>
#include <corolib/when_all.h>

#include <iostream>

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

task<int> echoServer(io_service& ioSvc, socket& listeningSocket_)
{
    auto acceptingSocket_ = socket::create_tcpv4(ioSvc);
    
    socket_wrapper listeningSocket(listeningSocket_);
    co_await listeningSocket.accept(acceptingSocket_);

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

task<int> task1(io_service& ioSvc, socket& listeningSocket)
{
    auto stopOnExit = on_scope_exit([&] { ioSvc.stop(); });
    co_await echoServer(ioSvc, listeningSocket);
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

    socket listeningSocket = socket::create_tcpv4(ioSvc);

    listeningSocket.bind(ipv4_endpoint{ ipv4_address::loopback(), 0 });
    listeningSocket.listen(3);

    ip_endpoint serverAddress = listeningSocket.local_endpoint();
    saveServerAddress(serverAddress);

    task t1 = task1(ioSvc, listeningSocket);
    task t2 = task2(ioSvc);
    co_await when_all(t1, t2);
}

void mainflow1()
{
    task<void> t = mainflow();
    t.start();
    t.wait();
}

int main()
{
    set_print_level(0x09);      // Use 0x03 to follow the flow in corolib
    mainflow1();
    return 0;
}
