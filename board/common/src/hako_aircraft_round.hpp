#ifndef HAKO_AIRCRAFT_ROUND_HPP
#define HAKO_AIRCRAFT_ROUND_HPP

#include <cstddef>
#include <vector>

/* All operations are protected by the world's mutex. A retired aircraft keeps
 * its slot and command, but no longer owes the world a command. */
class HakoAircraftRound {
public:
	explicit HakoAircraftRound(std::size_t count)
		: slots(count), missing(count) {}

	bool attach(std::size_t index)
	{
		if (index >= slots.size() || slots[index].attached) {
			return false;
		}
		slots[index] = {true, true, true};
		--missing;
		++active;
		return true;
	}

	bool submit(std::size_t index)
	{
		auto &slot = slots[index];
		if (!slot.active || slot.ready) {
			return false;
		}
		slot.ready = true;
		--waiting;
		return true;
	}

	void retire(std::size_t index)
	{
		auto &slot = slots[index];
		if (slot.active) {
			if (!slot.ready) {
				--waiting;
			}
			slot.active = false;
			--active;
		}
	}

	bool all_attached() const { return missing == 0; }
	bool ready() const { return missing == 0 && waiting == 0 && active != 0; }
	bool attached(std::size_t index) const { return slots[index].attached; }
	bool running(std::size_t index) const { return slots[index].active; }

	template<class Step>
	void ordered(Step step) const
	{
		for (std::size_t i = 0; i < slots.size(); ++i) {
			step(i);
		}
	}

	void complete()
	{
		waiting = active;
		for (auto &slot : slots) {
			slot.ready = !slot.active;
		}
	}

private:
	struct Slot {
		bool attached = false;
		bool active = false;
		bool ready = false;
	};
	std::vector<Slot> slots;
	std::size_t missing;
	std::size_t waiting = 0;
	std::size_t active = 0;
};

#endif
