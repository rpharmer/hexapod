#include "async_outbound_queue.hpp"

#include <iostream>
#include <vector>

int main() {
    hexapod_bridge::AsyncOutboundQueue queue;
    bool ok = true;
    auto check = [&](bool condition, const char* name) {
        if (!condition) std::cerr << "FAIL: " << name << '\n';
        ok &= condition;
    };
    check(queue.enqueue_hello({1, 2}, 100), "HELLO queued");
    check(!queue.enqueue_hello({3}, 100), "second HELLO rejected");
    check(queue.enqueue_state({10}, 110), "first state waits behind HELLO");
    check(queue.enqueue_state({11}, 111), "newest state replaces pending");
    check(queue.replaced_states() == 1, "replacement counted");
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({1, 2}),
          "HELLO remains first");
    queue.mark_attempted();
    queue.advance(2);
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({11}),
          "latest pending state promoted");
    queue.mark_attempted();  // Simulated SSL_ERROR_WANT_WRITE: bytes must stay immutable.
    check(queue.enqueue_state({12}, 112), "new state can wait behind TLS retry");
    check(queue.enqueue_state({13}, 113), "newest pending state wins");
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({11}),
          "in-flight retry bytes never replaced");
    check(queue.replaced_states() == 2, "second replacement counted");
    check(queue.prune(109), "unexpired in-flight state allowed");
    queue.advance(1);
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({13}),
          "latest state promoted after write completion");
    check(!queue.prune(113), "expired active state faults link");
    queue.clear();
    check(queue.front() == nullptr, "disconnect clears all queued bytes");
    check(queue.enqueue_state({20}, 200), "fresh state queued");
    check(queue.enqueue_state({21}, 210), "unattempted state may be replaced");
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({21}),
          "unattempted state replaced immediately");
    queue.clear();
    check(queue.enqueue_hello({1, 2, 3}, 500), "new HELLO queued");
    queue.mark_attempted();
    queue.advance(1);
    check(queue.front() && queue.front()->offset == 1,
          "partial TLS write keeps exact remaining suffix");
    check(queue.enqueue_state({22}, 100), "state queued behind partial HELLO");
    check(queue.prune(100), "expired unsent state drops without faulting HELLO");
    queue.advance(2);
    check(queue.front() == nullptr, "expired pending state is never promoted");
    check(queue.enqueue_state({30}, 600), "state queued for control-priority test");
    check(queue.enqueue_control({31}, 550), "control receipt queued");
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({31}),
          "control receipt precedes an unattempted state");
    check(queue.enqueue_control({32}, 560), "second control receipt queued");
    queue.advance(1);
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({32}),
          "control receipts retain their order");
    queue.advance(1);
    check(queue.front() && queue.front()->bytes == std::vector<uint8_t>({30}),
          "state follows all receipts");
    queue.clear();
    check(queue.enqueue_control({40}, 700), "control frame queued before deadline");
    check(queue.enqueue_control({41}, 650), "pending control frame queued");
    check(!queue.prune(650), "expired unsent control receipt faults link");
    return ok ? 0 : 1;
}
