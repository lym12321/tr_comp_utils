//
// Created by fish on 2026/1/8.
//

#pragma once

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"
#include "bsp/sys.h"
#include "bsp/def.h"

#include <cstring>
#include <utility>
#include <new>
#include <type_traits>

namespace os {
    class task {
    public:
        enum class Priority : UBaseType_t {
            IDLE = osPriorityIdle,
            LOW = osPriorityLow,
            MEDIUM = osPriorityNormal,
            HIGH = osPriorityHigh,
            REALTIME = osPriorityRealtime
        };

        task() = default;
        explicit task(TaskHandle_t h) : handle_(h) {}

        task(const task&) = delete;
        task& operator=(const task&) = delete;

        task(task&& other) noexcept : handle_(other.handle_) {
            other.handle_ = nullptr;
        }
        task& operator=(task&& other) noexcept {
            if (this != &other) {
                handle_ = other.handle_;
                other.handle_ = nullptr;
            }
            return *this;
        }

        template <typename Fn, typename Arg>
        task(Fn&& fn, Arg&& arg, const char *name, uint32_t stack_depth_words, Priority priority) {
            create_impl(std::forward<Fn>(fn), std::forward<Arg>(arg), name,
                        stack_depth_words, priority, &handle_);
        }

        // Uses the FreeRTOS heap for the task stack/TCB (and callable thunk when capturing).
        template <typename Fn, typename Arg>
        static task create(Fn&& fn, Arg&& arg, const char *name, uint32_t stack_depth_words, Priority priority) {
            TaskHandle_t handle = nullptr;
            if (!create_impl(std::forward<Fn>(fn), std::forward<Arg>(arg), name,
                             stack_depth_words, priority, &handle)) {
                return task{};
            }
            return task{handle};
        }

        static void sleep(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
        static void sleep_seconds(uint32_t s) {
            constexpr uint32_t max_chunk_s = 4000000U;
            while (s > 0) {
                const uint32_t chunk = s > max_chunk_s ? max_chunk_s : s;
                vTaskDelay(pdMS_TO_TICKS(chunk * 1000U));
                s -= chunk;
            }
        }
        static void sleep_until_ms(uint32_t ms, TickType_t &last_wake_time) {
            vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(ms));
        }

        static task current() { return task(xTaskGetCurrentTaskHandle()); }
        void del() {
            if (!handle_) return;
            auto h = handle_;
            handle_ = nullptr;
            vTaskDelete(h);
        }
        void suspend() const { if (handle_) vTaskSuspend(handle_); }
        void resume() const { if (handle_) vTaskResume(handle_); }
        static void yield() { taskYIELD(); }

        [[nodiscard]] TaskHandle_t handle() const { return handle_; }
        explicit operator bool() const { return handle_ != nullptr; }
    private:
        template <typename Fn, typename Arg>
        static bool create_impl(Fn&& fn, Arg&& arg, const char *name,
                                uint32_t stack_depth_words, Priority priority,
                                TaskHandle_t *handle) {
            using FnT = std::decay_t<Fn>;
            using ArgT = std::decay_t<Arg>;

            static_assert(std::is_invocable_r_v<void, FnT, ArgT>, "task expects callable: void fn(arg)");

            if constexpr (std::is_convertible_v<FnT, TaskFunction_t> && std::is_null_pointer_v<ArgT>) {
                static_assert(sizeof(TaskFunction_t) == sizeof(void *));
                TaskFunction_t fn_ptr = fn;
                if (fn_ptr == nullptr) {
                    if (handle != nullptr) *handle = nullptr;
                    return false;
                }
                void *encoded = nullptr;
                std::memcpy(&encoded, &fn_ptr, sizeof(fn_ptr));
                struct DirectPort {
                    static void run(void *p) {
                        TaskFunction_t target = nullptr;
                        std::memcpy(&target, &p, sizeof(target));
                        target(nullptr);
                        vTaskDelete(nullptr);
                    }
                };
                const BaseType_t ok = xTaskCreate(
                    &DirectPort::run, name, stack_depth_words, encoded,
                    static_cast<UBaseType_t>(priority), handle
                );
                if (ok != pdPASS && handle != nullptr) *handle = nullptr;
                return ok == pdPASS;
            } else {
                struct Thunk {
                    FnT fn; ArgT arg;
                    static void port(void *p) {
                        auto *self = static_cast<Thunk *>(p);
                        self->fn(self->arg);
                        self->~Thunk();
                        vPortFree(self);
                        vTaskDelete(nullptr);
                    }
                };
                static_assert(alignof(Thunk) <= portBYTE_ALIGNMENT, "task thunk alignment exceeds FreeRTOS heap alignment");

                void *mem = pvPortMalloc(sizeof(Thunk));
                if (!mem) {
                    if (handle != nullptr) *handle = nullptr;
                    return false;
                }

                auto *thunk = new (mem) Thunk { std::forward<Fn>(fn), std::forward<Arg>(arg) };
                const BaseType_t ok = xTaskCreate(
                    &Thunk::port, name, stack_depth_words, thunk,
                    static_cast<UBaseType_t>(priority), handle
                );
                if (ok != pdPASS) {
                    thunk->~Thunk();
                    vPortFree(thunk);
                    if (handle != nullptr) *handle = nullptr;
                    return false;
                }
                return true;
            }
        }

        TaskHandle_t handle_ = nullptr;
    };

    class signal {
    public:
        static bool action(const task &task, int sig) {
            if (!task || sig < 0 || sig >= 32) return false;
            uint32_t bit = 1u << sig;

            if (bsp_sys_in_isr()) {
                BaseType_t hpw = pdFALSE;
                auto re = xTaskNotifyFromISR(task.handle(), bit, eSetBits, &hpw);
                portYIELD_FROM_ISR(hpw);
                return re == pdPASS;
            } else {
                return xTaskNotify(task.handle(), bit, eSetBits) == pdPASS;
            }
        }

        static bool wait(int sig, uint32_t timeout = UINT32_MAX) {
            if (bsp_sys_in_isr() || sig < 0 || sig >= 32) return false;
            const uint32_t bit = 1u << sig;
            const TickType_t start = xTaskGetTickCount();
            TickType_t remaining = timeout;

            for (;;) {
                if ((ulTaskNotifyValueClear(nullptr, bit) & bit) != 0) return true;
                if (remaining == 0) return false;

                uint32_t value = 0;
                if (xTaskNotifyWait(0, bit, &value, remaining) != pdTRUE) return false;
                if ((value & bit) != 0) return true;

                if (timeout == portMAX_DELAY) continue;
                const TickType_t elapsed = xTaskGetTickCount() - start;
                if (elapsed >= timeout) return false;
                remaining = timeout - elapsed;
            }
        }
    };

    template <typename T>
    class queue {
        static_assert(std::is_trivially_copyable_v<T>, "queue items must be trivially copyable");

    public:
        // Create during initialization and retain until reset.
        explicit queue(unsigned long length) : queue_(xQueueCreate(length, sizeof(T))), length_(length) {
            BSP_ASSERT(queue_ != nullptr);
        }

        queue(const queue&) = delete;
        queue& operator=(const queue&) = delete;
        queue(queue&&) = delete;
        queue& operator=(queue&&) = delete;

        bool send(const T &data) {
            if (bsp_sys_in_isr()) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                auto re = xQueueSendFromISR(queue_, &data, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                return re == pdTRUE;
            } else {
                return xQueueSend(queue_, &data, 0) == pdTRUE;
            }
        }

        bool receive(T& data, TickType_t ticks_to_wait = 0) {
            if (bsp_sys_in_isr()) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                auto re = xQueueReceiveFromISR(queue_, &data, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                return re == pdTRUE;
            } else {
                return xQueueReceive(queue_, &data, ticks_to_wait) == pdTRUE;
            }
        }

        // Only valid for a queue of length one.
        bool overwrite(const T &data) {
            if (length_ != 1) return false;
            if (bsp_sys_in_isr()) {
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                auto re = xQueueOverwriteFromISR(queue_, &data, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                return re == pdTRUE;
            } else {
                return xQueueOverwrite(queue_, &data) == pdTRUE;
            }
        }

        // Task context only.
        [[nodiscard]] bool reset() const {
            if (bsp_sys_in_isr()) return false;
            return xQueueReset(queue_) == pdTRUE;
        }

        [[nodiscard]] unsigned long size() const {
            return bsp_sys_in_isr() ?
                uxQueueMessagesWaitingFromISR(queue_) : uxQueueMessagesWaiting(queue_);
        }

        // Task context only.
        [[nodiscard]] unsigned long available() const {
            if (bsp_sys_in_isr()) return 0;
            return uxQueueSpacesAvailable(queue_);
        }
    private:
        QueueHandle_t queue_;
        unsigned long length_;
    };
}
