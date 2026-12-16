/**
* @file cd_server2_client2.cpp
* @brief
* Based upon ../examples-cc/cd_server2_client2.cpp
*
* @author Johan Vanslembrouck
*/

#include <cppcoro/io_service.hpp>
#include <cppcoro/net/ipv4_endpoint.hpp>
#include <cppcoro/net/socket.hpp>
#include <cppcoro/on_scope_exit.hpp>

#include <corolib/async_task.h>
#include <corolib/when_all.h>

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

task<int> server(io_service& ioSvc, socket listeningSocket_)
{
    auto s_ = socket::create_tcpv4(ioSvc);

    socket_wrapper listeningSocket(listeningSocket_);
    co_await listeningSocket.accept(s_);

    socket_wrapper s(s_);
    co_await s.disconnect();
    co_return 0;
}

task<int> client(io_service& ioSvc, ip_endpoint& serverAddress)
{
    auto s_ = socket::create_tcpv4(ioSvc);
    s_.bind(ipv4_endpoint{ ipv4_address::loopback(), 0 });

    socket_wrapper s(s_);
    co_await s.connect(serverAddress);
    co_await s.disconnect();
    co_return 0;
}

task<int> task1(io_service& ioSvc, task<int>& serverTask, task<int>& clientTask)
{
    auto stopOnExit = on_scope_exit([&] { ioSvc.stop(); });
    co_await when_all(serverTask, clientTask);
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

    ip_endpoint serverAddress;

    auto serverSocket = socket::create_tcpv4(ioSvc);
    serverSocket.bind(ipv4_endpoint{ ipv4_address::loopback(), 0 });
    serverSocket.listen(3);
    serverAddress = serverSocket.local_endpoint();

    task<int> serverTask = server(ioSvc, std::move(serverSocket));
    task<int> clientTask = client(ioSvc, serverAddress);
 
    task<int> t1 = task1(ioSvc, serverTask, clientTask);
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
