#include "MapRequestQueue.h"

#include "TestSupport.h"
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

namespace
{

newmap::app::MapRequest Request(const char* filename, const double marker)
{
    newmap::app::MapRequest request{};
    std::strncpy(request.filename, filename, sizeof(request.filename) - 1);
    request.start_x = marker;
    return request;
}

} // namespace

int main()
{
    using newmap::app::IsSafeXodrFilename;
    REQUIRE(IsSafeXodrFilename("map.xodr"));
    REQUIRE(!IsSafeXodrFilename(""));
    REQUIRE(!IsSafeXodrFilename("map.xml"));
    REQUIRE(!IsSafeXodrFilename("../map.xodr"));
    REQUIRE(!IsSafeXodrFilename("folder/map.xodr"));
    REQUIRE(!IsSafeXodrFilename("folder\\map.xodr"));

    newmap::app::MapRequestQueue queue(2);
    REQUIRE(queue.TryPush(Request("a.xodr", 1.0)));
    REQUIRE(queue.TryPush(Request("b.xodr", 2.0)));
    REQUIRE(!queue.TryPush(Request("c.xodr", 3.0)));
    REQUIRE(queue.size() == 2);
    newmap::app::MapRequest popped{};
    REQUIRE(queue.WaitPop(&popped));
    REQUIRE(popped.start_x == 1.0);
    REQUIRE(queue.WaitPop(&popped));
    REQUIRE(popped.start_x == 2.0);

    // Exercise the actual wait/notify path rather than only the non-blocking
    // capacity branch.
    newmap::app::MapRequestQueue asynchronous(1);
    newmap::app::MapRequest received{};
    bool received_request = false;
    std::thread consumer([&] { received_request = asynchronous.WaitPop(&received); });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    REQUIRE(asynchronous.TryPush(Request("async.xodr", 4.0)));
    consumer.join();
    REQUIRE(received_request);
    REQUIRE(std::strcmp(received.filename, "async.xodr") == 0);
    REQUIRE(received.start_x == 4.0);

    // Closing wakes a blocked consumer so a failed UDP listener cannot leave
    // the main thread waiting forever. Queued requests are drained first.
    newmap::app::MapRequestQueue closing(1);
    bool close_result = true;
    std::thread closing_consumer([&] { close_result = closing.WaitPop(&received); });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    closing.Close();
    closing_consumer.join();
    REQUIRE(!close_result);
    REQUIRE(!closing.TryPush(Request("after-close.xodr", 5.0)));

    newmap::app::MapRequestQueue draining(1);
    REQUIRE(draining.TryPush(Request("queued.xodr", 6.0)));
    draining.Close();
    REQUIRE(draining.WaitPop(&popped));
    REQUIRE(popped.start_x == 6.0);
    REQUIRE(!draining.WaitPop(&popped));
    REQUIRE(!draining.WaitPop(nullptr));

    newmap::app::MapRequestQueue disabled(0);
    REQUIRE(!disabled.TryPush(Request("ignored.xodr", 0.0)));

    std::cout << "map_request_queue_test: OK\n";
    return 0;
}
