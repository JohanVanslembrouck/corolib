/**
 * @file runeventqueue.h
 * @brief
 *
 * @author Johan Vanslembrouck
 */

#ifndef _RUNEVENTQUEUE_H_
#define _RUNEVENTQUEUE_H_

#include <corolib/eventqueue.h>
#include <corolib/print.h>

constexpr int ARRAYSIZE = 16;   // Use 2^N

struct CompletionInfo
{
    int index;
    std::function<void(int)> op;
};

using EventQueueCompletionInfo = QueueThreadSafe<CompletionInfo, ARRAYSIZE>;

// Use big size that supersedes the number of events in the applications
void runEventQueue(EventQueueCompletionInfo& queue, int size = 100000)
{
    print(PRI5, "runEventQueue: begin\n");
    for (int i = 0; i < size; i++)
    {
        print(PRI5, "runEventQueue(): std::function<void(void)> fun = queue.pop();\n");
        CompletionInfo ci = queue.pop();
        print(PRI5, "runEventQueue(): before ci.op(ci.index);\n");
        ci.op(ci.index);
        print(PRI5, "runEventQueue(): after ci.op(ci.index);\n");
        if (queue.stopped())
            break;
    }
    // Process elements that are still in the queue
    int length = queue.length();
    print(PRI5, "runEventQueue: queue.length() = %zd\n", length);
    for (int i = 0; i < length; i++)
    {
        CompletionInfo ci = queue.pop();
        print(PRI5, "runEventQueue(): before ci.op(ci.index);\n");
        ci.op(ci.index);
        print(PRI5, "runEventQueue(): after ci.op(ci.index);\n");
    }
    print(PRI5, "runEventQueue: end\n");
}

#endif
