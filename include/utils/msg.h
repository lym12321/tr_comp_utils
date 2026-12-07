//
// Created by fish on 2026/3/25.
//

#pragma once

#if __has_include("bsp/can.h")

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "utils/crc.h"
#include "utils/os.h"
#include "semphr.h"
#include "bsp/can.h"
#include "bsp/time.h"

namespace msg {
    namespace detail {
        inline constexpr size_t max_payload_size = 222; // (222 + 2) / 7 == 32 frames (5-bit idx 0..31)

        template <typename T>
        uint16_t calc_payload_crc(const uint8_t *payload) {
            const uint8_t schema_tag = static_cast<uint8_t>(sizeof(T));
            const uint16_t seed = crc16::calc(&schema_tag, 1, 0xffff);
            return crc16::calc(payload, sizeof(T), seed);
        }

        template <bsp_can_e Port, uint32_t Id>
        struct rx_slot {
            static inline void *owner = nullptr;
        };
    }

    // Classic CAN segmented link: each frame carries [seq:3 | idx:5] + up to 7 stream bytes,
    // ending with a 2-byte CRC16 seeded with sizeof(T). Peers must share T's layout and byte order.
    template <typename T, bsp_can_e _port, uint32_t _id, int queue_size = 64>
    class can_sender {
        static_assert(std::is_trivially_copyable_v<T>);
        static_assert(sizeof(T) > 0 && sizeof(T) <= detail::max_payload_size);
        static_assert(queue_size > 0);

        static constexpr size_t stream_len = sizeof(T) + sizeof(uint16_t);
        static constexpr uint8_t pkg_num = static_cast<uint8_t>((stream_len + 6U) / 7U);
        using slot_t = detail::rx_slot<_port, _id>;
        static_assert(pkg_num <= queue_size);
        static constexpr uint32_t stack_words = 256;

    public:
        constexpr explicit can_sender(uint8_t pkgs_per_ms = 1) : _pkgs_per_ms(pkgs_per_ms) {}

        can_sender(const can_sender&) = delete;
        can_sender& operator=(const can_sender&) = delete;
        can_sender(can_sender&&) = delete;
        can_sender& operator=(can_sender&&) = delete;

        T *operator()() { return &data; }

        void init() {
            BSP_ASSERT(!_inited && !bsp_sys_in_isr() && _pkgs_per_ms > 0);
            _send_mutex = xSemaphoreCreateMutexStatic(&_send_mutex_buf);
            _pkg_queue = xQueueCreateStatic(
                queue_size, sizeof(can_pkg_t), _queue_storage, &_queue_buf
            );
            BSP_ASSERT(_send_mutex != nullptr && _pkg_queue != nullptr);
            TaskHandle_t handle = xTaskCreateStatic(
                &can_sender::worker, "can_sender", stack_words, this,
                static_cast<UBaseType_t>(os::task::Priority::REALTIME),
                _stack, &_task_buf
            );
            BSP_ASSERT(handle != nullptr);
            _inited = true;
        }

        bool send() {
            if (!_inited || bsp_sys_in_isr()) return false;

            uint8_t stream[stream_len];
            std::memcpy(stream, &data, sizeof(T));
            const uint16_t crc = detail::calc_payload_crc<T>(stream);
            std::memcpy(stream + sizeof(T), &crc, sizeof(crc));

            if (xSemaphoreTake(_send_mutex, portMAX_DELAY) != pdTRUE) return false;
            if (uxQueueSpacesAvailable(_pkg_queue) < pkg_num) {
                (void) xSemaphoreGive(_send_mutex);
                return false;
            }
            const uint8_t seq = _tx_seq++;
            for (uint8_t idx = 0; idx < pkg_num; idx++) {
                const size_t offset = static_cast<size_t>(idx) * 7U;
                const uint8_t chunk_len = (idx + 1U < pkg_num)
                    ? 7U
                    : static_cast<uint8_t>(stream_len - offset);
                can_pkg_t pkg{};
                pkg.len = static_cast<uint8_t>(1U + chunk_len);
                pkg.data[0] = static_cast<uint8_t>(((seq & 0x07U) << 5U) | (idx & 0x1FU));
                std::memcpy(pkg.data + 1, stream + offset, chunk_len);
                if (xQueueSend(_pkg_queue, &pkg, 0) != pdTRUE) {
                    (void) xSemaphoreGive(_send_mutex);
                    return false;
                }
            }
            (void) xSemaphoreGive(_send_mutex);
            return true;
        }

    private:
        struct can_pkg_t {
            uint8_t len;
            uint8_t data[8];
        };

        static void worker(void *arg) {
            auto *self = static_cast<can_sender *>(arg);
            can_pkg_t pkg{};
            bool pending = false;
            for (;;) {
                if (!pending && xQueueReceive(self->_pkg_queue, &pkg, portMAX_DELAY) != pdTRUE) continue;
                pending = true;
                uint8_t cur_pkgs = 0;
                while (cur_pkgs < self->_pkgs_per_ms) {
                    if (bsp_can_send(_port, _id, pkg.data, pkg.len) != BSP_STATUS_OK) break;
                    pending = false;
                    cur_pkgs++;
                    if (cur_pkgs == self->_pkgs_per_ms ||
                        xQueueReceive(self->_pkg_queue, &pkg, 0) != pdTRUE) break;
                    pending = true;
                }
                os::task::sleep(1);
            }
        }

        T data {};
        uint8_t _pkgs_per_ms;
        uint8_t _tx_seq = 0;
        bool _inited = false;
        SemaphoreHandle_t _send_mutex = nullptr;
        QueueHandle_t _pkg_queue = nullptr;
        StaticSemaphore_t _send_mutex_buf {};
        StaticQueue_t _queue_buf {};
        alignas(StaticQueue_t) uint8_t _queue_storage[queue_size * sizeof(can_pkg_t)] {};
        StaticTask_t _task_buf {};
        StackType_t _stack[stack_words] {};
    };

    template <typename T, bsp_can_e _port, uint32_t _id>
    class can_receiver {
        static_assert(std::is_trivially_copyable_v<T>);
        static_assert(sizeof(T) > 0 && sizeof(T) <= detail::max_payload_size);

        static constexpr size_t stream_len = sizeof(T) + sizeof(uint16_t);
        static constexpr uint8_t pkg_num = static_cast<uint8_t>((stream_len + 6U) / 7U);
        using slot_t = detail::rx_slot<_port, _id>;

    public:
        constexpr can_receiver() = default;

        can_receiver(const can_receiver&) = delete;
        can_receiver& operator=(const can_receiver&) = delete;
        can_receiver(can_receiver&&) = delete;
        can_receiver& operator=(can_receiver&&) = delete;

        // Register once; the receiver must retain its address until reset.
        void init() {
            BSP_ASSERT(!bsp_sys_in_isr() && slot_t::owner == nullptr);
            slot_t::owner = this;
            BSP_ASSERT(bsp_can_set_callback(_port, _id, &can_receiver::callback) == BSP_STATUS_OK);
        }

        struct state_t {
            T data {};
            uint32_t timestamp = 0;
            bool valid = false;
        };

        T *operator()() { return &_data; }
        state_t state() const {
            const unsigned long state = bsp_sys_enter_critical();
            const state_t copy = { .data = _data, .timestamp = timestamp, .valid = _valid };
            bsp_sys_exit_critical(state);
            return copy;
        }
        uint32_t timestamp = 0;

    private:
        T _data {};
        uint8_t _buf[stream_len] {};
        uint8_t _active_seq = 0;
        uint8_t _expected_idx = 0;
        bool _valid = false;

        static constexpr size_t expected_chunk_len(uint8_t idx) {
            return (idx + 1U < pkg_num) ? 7U : (stream_len - static_cast<size_t>(idx) * 7U);
        }

        static void callback(bsp_can_e, uint32_t, const uint8_t *data, size_t len) {
            auto *self = static_cast<can_receiver *>(slot_t::owner);
            if (self != nullptr) self->handle(data, len);
        }

        void handle(const uint8_t *data, size_t len) {
            if (data == nullptr || len < 2U || len > 8U) return;

            const uint8_t seq = static_cast<uint8_t>((data[0] >> 5U) & 0x07U);
            const uint8_t idx = static_cast<uint8_t>(data[0] & 0x1FU);
            const size_t chunk_len = len - 1U;

            if (idx == 0U) {
                _expected_idx = 0U;
                if (chunk_len != expected_chunk_len(0U)) return;
                std::memcpy(_buf, data + 1, chunk_len);
                if constexpr (pkg_num > 1U) {
                    _active_seq = seq;
                    _expected_idx = 1U;
                    return;
                }
            } else {
                if (_expected_idx == 0U || seq != _active_seq ||
                    idx != _expected_idx || idx >= pkg_num ||
                    chunk_len != expected_chunk_len(idx)) {
                    _expected_idx = 0U;
                    return;
                }
                std::memcpy(_buf + static_cast<size_t>(idx) * 7U, data + 1, chunk_len);
                if (idx + 1U < pkg_num) {
                    ++_expected_idx;
                    return;
                }
                _expected_idx = 0U;
            }

            uint16_t expected_crc;
            std::memcpy(&expected_crc, _buf + sizeof(T), sizeof(expected_crc));
            if (detail::calc_payload_crc<T>(_buf) != expected_crc) return;

            T next;
            std::memcpy(&next, _buf, sizeof(T));
            const uint32_t now = bsp_time_get_ms_isr();
            const unsigned long state = bsp_sys_enter_critical();
            _data = next;
            timestamp = now;
            _valid = true;
            bsp_sys_exit_critical(state);
        }
    };
}

#endif // __has_include("bsp/can.h")
