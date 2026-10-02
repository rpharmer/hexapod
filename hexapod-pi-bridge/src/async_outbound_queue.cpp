#include "async_outbound_queue.hpp"

#include <utility>

namespace hexapod_bridge {

bool AsyncOutboundQueue::enqueue_hello(std::vector<uint8_t> bytes,
                                       int64_t deadline_ms) {
    if (bytes.empty() || deadline_ms <= 0 || active_ || pending_state_ ||
        !pending_controls_.empty()) return false;
    active_ = Frame{std::move(bytes), deadline_ms, 0, false, false};
    return true;
}

bool AsyncOutboundQueue::enqueue_control(std::vector<uint8_t> bytes,
                                         int64_t deadline_ms) {
    if (bytes.empty() || deadline_ms <= 0 || pending_controls_.size() >= 4)
        return false;
    Frame frame{std::move(bytes), deadline_ms, 0, false, false};
    if (active_ && active_->state && !active_->attempted) {
        if (!pending_state_) pending_state_ = std::move(active_);
        else ++replaced_states_;
        active_ = std::move(frame);
    } else if (!active_) active_ = std::move(frame);
    else pending_controls_.push_back(std::move(frame));
    return true;
}

bool AsyncOutboundQueue::enqueue_state(std::vector<uint8_t> bytes,
                                       int64_t deadline_ms) {
    if (bytes.empty() || deadline_ms <= 0) return false;
    Frame frame{std::move(bytes), deadline_ms, 0, false, true};
    if (!active_) active_ = std::move(frame);
    else if (active_->state && !active_->attempted) {
        active_ = std::move(frame);
        ++replaced_states_;
    } else {
        if (pending_state_) ++replaced_states_;
        pending_state_ = std::move(frame);
    }
    return true;
}

const AsyncOutboundQueue::Frame* AsyncOutboundQueue::front() const {
    return active_ ? &*active_ : nullptr;
}

void AsyncOutboundQueue::mark_attempted() {
    if (active_) active_->attempted = true;
}

void AsyncOutboundQueue::advance(std::size_t written) {
    if (!active_ || written > active_->bytes.size() - active_->offset) return;
    active_->offset += written;
    if (active_->offset == active_->bytes.size()) {
        if (!pending_controls_.empty()) {
            active_ = std::move(pending_controls_.front());
            pending_controls_.pop_front();
        } else {
            active_ = std::move(pending_state_);
            pending_state_.reset();
        }
    }
}

bool AsyncOutboundQueue::prune(int64_t now_ms) {
    if (pending_state_ && now_ms >= pending_state_->deadline_ms)
        pending_state_.reset();
    if (active_ && now_ms >= active_->deadline_ms) return false;
    for (const auto& control : pending_controls_)
        if (now_ms >= control.deadline_ms) return false;
    return true;
}

void AsyncOutboundQueue::clear() {
    active_.reset();
    pending_controls_.clear();
    pending_state_.reset();
}

}  // namespace hexapod_bridge
