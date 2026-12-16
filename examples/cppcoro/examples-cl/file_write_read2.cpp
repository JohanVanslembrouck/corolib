/**
* @file file_write_read2.cpp
* @brief
* Based upon ../examples-cc/file_write_read2.cpp
* 
* @author Johan Vanslembrouck
*/

#include <cppcoro/io_service.hpp>
#include <cppcoro/read_only_file.hpp>
#include <cppcoro/write_only_file.hpp>
#include <cppcoro/read_write_file.hpp>
#include <cppcoro/on_scope_exit.hpp>

#include <corolib/async_task.h>
#include <corolib/when_all.h>

#include <random>
#include <thread>
#include <cassert>
#include <string>

#include "cppcoro_wrapper.hpp"

#include "../examples-cc/io_service_fixture.hpp"
#include "../examples-cc/temp_dir_fixture.hpp"

#include <ostream>

#include "../examples-cc/check.hpp"

using namespace corolib;

cppcoro_wrapper cc_wrapper;

#if USE_LAZY_START_TASKS
#define task async_ltask
#else
#define task async_task
#endif

task<void> write(cppcoro::io_service& ioService, std::filesystem::path& filePath)
{
    std::printf(" starting write\n"); std::fflush(stdout);
    { // Without this extra scope, the application may sometimes abort. FFS.
        auto f = cppcoro::write_only_file::open(ioService, filePath);

        CHECK(f.size() == 0);

        write_only_file_wrapper wofw(f);

        char buffer[1024];
        char c = 'a';
        for (size_t i = 0; i < sizeof(buffer); ++i, c = (c == 'z' ? 'a' : c + 1))
        {
            buffer[i] = c;
        }

        for (int chunk = 0; chunk < 10; ++chunk)
        {
            co_await wofw.write(chunk * sizeof(buffer), buffer, sizeof(buffer));
        }
    }
    co_return;
}

task<void> read(cppcoro::io_service& ioService, std::filesystem::path& filePath)
{
    std::printf(" starting read\n"); std::fflush(stdout);
    { // Without this extra scope, the application may sometimes abort. FFS.
        auto f = cppcoro::read_only_file::open(ioService, filePath);

        const auto fileSize = f.size();

        read_only_file_wrapper rofw(f);

        CHECK(fileSize == 10240);

        char buffer[20];

        for (std::uint64_t i = 0; i < fileSize;)
        {
            auto bytesRead = co_await rofw.read(i, buffer, 20);
            for (size_t j = 0; j < bytesRead; ++j, ++i)
            {
                CHECK(buffer[j] == ('a' + ((i % 1024) % 26)));
            }
        }
    }
    co_return;
}

task<int> task1(cppcoro::io_service& ioService, std::filesystem::path& filePath)
{
    auto stopOnExit = cppcoro::on_scope_exit([&] { ioService.stop(); });
    co_await write(ioService, filePath);
    co_await read(ioService, filePath);
    co_return 0;
}

task<int> task2(cppcoro::io_service& ioService)
{
    ioService.process_events();
    co_return 0;
}

task<void> mainflow()
{
    temp_dir_fixture temp_dir_fixture_;

	auto filePath = temp_dir_fixture_.temp_dir() / "foo";
    std::cout << "mainflow: filePath = " << filePath << "\n";

    cppcoro::io_service ioService;

    task<int> t1 = task1(ioService, filePath);
    task<int> t2 = task2(ioService);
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
