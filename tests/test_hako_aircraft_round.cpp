#include "hako_aircraft_round.hpp"

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstdio>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

static void require(bool condition)
{
	if (!condition) {
		std::abort();
	}
}

static void run(unsigned seed, bool early)
{
	HakoAircraftRound round(2);
	std::array<unsigned, 2> commands{};
	std::vector<unsigned> calls;
	std::mutex mutex;
	std::condition_variable condition;
	unsigned generation = 0;

	auto advance = [&] {
		if (round.ready()) {
			for (unsigned step = 0; step < 4; ++step) {
				round.ordered([&](std::size_t index) {
					calls.push_back(100 * index + commands[index]);
				});
			}
			round.complete();
			++generation;
			condition.notify_all();
		}
	};
	auto machine = [&](unsigned index) {
		std::mt19937 random(seed * 2 + index);
		auto delay = [&] {
			/* not sleep_for: on Windows its shortest sleep is a thousand times as long */
			const auto end = std::chrono::steady_clock::now() + std::chrono::microseconds(random() % 30);
			while (std::chrono::steady_clock::now() < end) {
				std::this_thread::yield();
			}
		};
		delay();
		std::unique_lock<std::mutex> lock(mutex);
		require(round.attach(index));
		require(!round.attach(index));
		advance();
		const unsigned count = early && index == 1 ? 2 : 6;
		for (unsigned command = 1; command <= count; ++command) {
			condition.wait(lock, [&] { return generation >= command; });
			lock.unlock();
			delay();
			lock.lock();
			commands[index] = command;
			require(round.submit(index));
			require(!round.submit(index));
			advance();
		}
		condition.wait(lock, [&] { return generation > count; });
		round.retire(index);
		advance();
	};
	std::thread first(machine, 0);
	std::thread second(machine, 1);
	first.join();
	second.join();

	/* The bootstrap and each command round must have the same call sequence.
	 * After machine 1 retires its last command continues to be delivered. */
	for (unsigned exchange = 0; exchange < generation; ++exchange) {
		for (unsigned step = 0; step < 4; ++step) {
			const unsigned offset = exchange * 8 + step * 2;
			require(calls[offset] == exchange);
			require(calls[offset + 1] == 100 + (early && exchange > 2 ? 2 : exchange));
		}
	}
	require(generation == 7);
}

int main()
{
	for (unsigned i = 0; i < 1000; ++i) {
		run(i, i % 2 != 0);
	}
	std::puts("1000 ordered aircraft exchanges passed");
}
