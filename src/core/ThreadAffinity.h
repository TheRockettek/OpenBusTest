#pragma once

#include <stdexcept>
#include <thread>

namespace openbus {

// Captures the constructing thread for explicit affinity checks.
class ThreadAffinity final {
  public:
    ThreadAffinity() noexcept = default;

    [[nodiscard]] bool isOwnerThread() const noexcept {
        return std::this_thread::get_id() == ownerThread_;
    }

    void requireOwnerThread(const char* message) const {
        if (!isOwnerThread()) {
            throw std::logic_error(message);
        }
    }

  private:
    std::thread::id ownerThread_ = std::this_thread::get_id();
};

} // namespace openbus
