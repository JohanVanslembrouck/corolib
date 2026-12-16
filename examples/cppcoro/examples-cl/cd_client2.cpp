/**
* @file cd_client2.cpp
* @brief
* Based upon ../examples-cc/cd_client2.cpp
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

task<int> client(io_service& ioSvc, ipv4_endpoint& serverAddress)
{
    auto s_ = socket::create_tcpv4(ioSvc);
    s_.bind(ipv4_endpoint{ ipv4_address::loopback(), 0 });
    
    socket_wrapper s(s_);
    co_await s.connect(serverAddress);
    co_await s.disconnect();
    co_return 0;
}

task<int> task1(io_service& ioSvc, task<int>& clientTask)
{
    auto stopOnExit = on_scope_exit([&] { ioSvc.stop(); });
    co_await clientTask;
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

    std::string serverAddressStr = readServerAddress();

    std::optional<ipv4_endpoint> serverAddressAux = cppcoro::net::ipv4_endpoint::from_string(serverAddressStr);
    ipv4_endpoint serverAddress = *serverAddressAux;

    task<int> clientTask = client(ioSvc, serverAddress);

    task<int> t1 = task1(ioSvc, clientTask);
    task<int> t2 = task2(ioSvc);
    co_await when_all(t1, t2);

    co_return;
}

void mainflow1()
{
    io_service ioSvc;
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
