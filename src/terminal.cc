//
// Created by fish on 2026/1/8.
//

#include "utils/terminal.h"
#include "utils/os.h"
#include "bsp/uart.h"
#include "bsp/sys.h"

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "task.h"

using namespace terminal;

namespace terminal {
    static constexpr uint8_t TERMINAL_CLEAR_ALL[] = "\033[2J\033[1H";
    static constexpr uint8_t TERMINAL_CLEAR_BEHIND[] = "\033[K";
    static constexpr size_t MAX_COMMANDS = 16;
    static constexpr size_t MAX_CMD_NAME_LEN = 24;
    static constexpr size_t MAX_CMD_HELP_LEN = 160;
    static constexpr size_t LINE_CAPACITY = BSP_SERIAL_BUFFER_SIZE;

    struct cmd_entry_t {
        char name[MAX_CMD_NAME_LEN];
        char help[MAX_CMD_HELP_LEN];
        std::function<void(const std::vector<std::string> &)> func;
    };

    static bsp_serial_t _port;
    static bool _inited = false;
    static char _buf[LINE_CAPACITY + 1];
    static size_t _buf_len = 0;
    static char _mem[TERMINAL_CMD_MEM_SIZE][LINE_CAPACITY + 1];
    static size_t _mem_len[TERMINAL_CMD_MEM_SIZE];
    static size_t mem_ptr = 0, mem_cur_ptr = 0, mem_count = 0;
    static bool last_was_cr = false;

    static std::atomic_bool task_running{false};
    static std::atomic_bool force_stop{false};
    static bool rx_overflow;
    static uint32_t rx_session, edit_session;
    static bool discard_line = false;
    static os::task terminal_task;
    static uint8_t rx_bytes[BSP_SERIAL_BUFFER_SIZE];
    static uint16_t rx_head, rx_tail;
    static_assert((sizeof(rx_bytes) & (sizeof(rx_bytes) - 1)) == 0);

    static cmd_entry_t cmds[MAX_COMMANDS];
    static size_t cmd_count = 0;
}

static void fill_buf(const char *val, size_t len) {
    if (_buf_len > 0) info("\033[%uD", static_cast<unsigned>(_buf_len));
    send(TERMINAL_CLEAR_BEHIND, sizeof(TERMINAL_CLEAR_BEHIND) - 1);
    _buf_len = std::min(len, LINE_CAPACITY);
    if (_buf_len > 0) {
        std::memcpy(_buf, val, _buf_len);
        send(reinterpret_cast<const uint8_t *>(_buf), _buf_len);
    }
    _buf[_buf_len] = '\0';
}

bool terminal::running() {
    return task_running.load(std::memory_order_relaxed) && edit_session == bsp_serial_session(_port);
}

bool terminal::cancelled() { return force_stop.load(std::memory_order_relaxed); }

void terminal::send(const uint8_t *data, size_t len) {
    if (!_inited || data == nullptr || len == 0 || bsp_sys_in_isr()) return;
    if (xTaskGetCurrentTaskHandle() != terminal_task.handle()) {
        (void) bsp_serial_send_async(_port, data, len);
        return;
    }
    while (len > 0) {
        const auto size = std::min(len, static_cast<size_t>(BSP_SERIAL_BUFFER_SIZE));
        const auto lock = bsp_sys_enter_critical();
        const auto status = edit_session == bsp_serial_session(_port) && !cancelled()
            ? bsp_serial_send_async(_port, data, size) : BSP_STATUS_OFFLINE;
        bsp_sys_exit_critical(lock);
        if (status == BSP_STATUS_BUSY) {
            os::task::sleep(1);
            continue;
        }
        if (status != BSP_STATUS_OK) return;
        data += size;
        len -= size;
    }
}

void terminal::info(const char *fmt, ...) {
    if (!_inited || fmt == nullptr || bsp_sys_in_isr()) return;
    va_list ap;
    va_start(ap, fmt);
    uint8_t buf[256];
    const int len = vsnprintf(reinterpret_cast<char *>(buf), sizeof(buf), fmt, ap);
    va_end(ap);
    if (len <= 0) return;
    const size_t send_len = std::min(static_cast<size_t>(len), sizeof(buf) - 1);
    send(buf, send_len);
}

static void show_prompt() {
    info("%s%s@%s:%s%s%s$\e[00m ", TERMINAL_COLOR_GREEN, "fish", "stm32", TERMINAL_COLOR_BLUE, "~", TERMINAL_COLOR_GREEN);
}

static void solve(bool after_cr) {
    if (_buf_len == 0) {
        show_prompt();
        return;
    }

    std::vector<std::string> args;
    size_t i = 0;
    while (i < _buf_len) {
        while (i < _buf_len && (_buf[i] == ' ' || _buf[i] == '\r' || _buf[i] == '\n')) ++i;
        const size_t start = i;
        while (i < _buf_len && _buf[i] != ' ' && _buf[i] != '\r' && _buf[i] != '\n') ++i;
        if (i > start) args.emplace_back(_buf + start, i - start);
    }

    if (args.empty()) {
        show_prompt();
        return;
    }

    const size_t last_idx = (mem_cur_ptr + TERMINAL_CMD_MEM_SIZE - 1) % TERMINAL_CMD_MEM_SIZE;
    if (mem_count == 0 || _mem_len[last_idx] != _buf_len || std::memcmp(_mem[last_idx], _buf, _buf_len) != 0) {
        std::memcpy(_mem[mem_cur_ptr], _buf, _buf_len);
        _mem[mem_cur_ptr][_buf_len] = '\0';
        _mem_len[mem_cur_ptr] = _buf_len;
        mem_cur_ptr = (mem_cur_ptr + 1) % TERMINAL_CMD_MEM_SIZE;
        if (mem_count < TERMINAL_CMD_MEM_SIZE) ++mem_count;
    }
    mem_ptr = 0;

    vTaskSuspendAll();
    const size_t count = cmd_count;
    (void) xTaskResumeAll();

    const cmd_entry_t *command = nullptr;
    for (size_t idx = 0; idx < count; ++idx) {
        if (args[0] == cmds[idx].name) {
            command = &cmds[idx];
            break;
        }
    }

    if (command != nullptr) {
        const auto lock = bsp_sys_enter_critical();
        const bool current = edit_session == bsp_serial_session(_port);
        task_running = current;
        // Ctrl-C may follow Enter (or CRLF) before this task has started the command.
        uint16_t rx_idx = rx_tail;
        if (after_cr && rx_idx != rx_head && rx_bytes[rx_idx % sizeof(rx_bytes)] == '\n') ++rx_idx;
        for (; current && rx_idx != rx_head; ++rx_idx) {
            const uint8_t c = rx_bytes[rx_idx % sizeof(rx_bytes)];
            if (c == '\r' || c == '\n') break;
            if (c == 3) {
                rx_tail = static_cast<uint16_t>(rx_idx + 1);
                force_stop = true;
                task_running = false;
                break;
            }
        }
        bsp_sys_exit_critical(lock);
        if (!current) return;
        if (running()) command->func(args);
        const auto finished = bsp_sys_enter_critical();
        task_running = false;
        const bool stopped = force_stop.exchange(false, std::memory_order_relaxed);
        bsp_sys_exit_critical(finished);
        if (stopped) info("\r\nstopped\r\n");
        show_prompt();
        return;
    }

    info("command not found: %s\r\n", args[0].c_str());
    show_prompt();
}

static void handle_history_up() {
    if (mem_ptr >= mem_count) return;
    ++mem_ptr;
    const size_t idx = (mem_cur_ptr + TERMINAL_CMD_MEM_SIZE - mem_ptr) % TERMINAL_CMD_MEM_SIZE;
    fill_buf(_mem[idx], _mem_len[idx]);
}

static void handle_history_down() {
    if (mem_ptr == 0) return;
    --mem_ptr;
    if (mem_ptr == 0) {
        fill_buf("", 0);
        return;
    }
    const size_t idx = (mem_cur_ptr + TERMINAL_CMD_MEM_SIZE - mem_ptr) % TERMINAL_CMD_MEM_SIZE;
    fill_buf(_mem[idx], _mem_len[idx]);
}

static void input(char c) {
    if (c == '\n' && last_was_cr) {
        last_was_cr = false;
        return;
    }
    last_was_cr = (c == '\r');

    if (discard_line) {
        if (c == '\r' || c == '\n') {
            discard_line = false;
            info("\r\ninput discarded\r\n");
            show_prompt();
        }
        return;
    }
    if (c == 3) {
        // Ctrl-C
        if (!task_running) return;
        task_running = false;
        force_stop = true;
        return;
    }
    if (task_running) return;
    if (c == '\r' || c == '\n') {
        info("\r\n");
        while (_buf_len > 0 && _buf[_buf_len - 1] == ' ') --_buf_len;
        _buf[_buf_len] = '\0';
        solve(c == '\r');
        _buf_len = 0;
        _buf[0] = '\0';
        return;
    }
    if (c == '\b' || c == 0x7f) {
        if (_buf_len == 0) return;
        info("\b \b");
        _buf[--_buf_len] = '\0';
        return;
    }
    if (c == '\t') {
        return;
    }
    if (c >= 0x20 && c <= 0x7e) {
        if (_buf_len >= LINE_CAPACITY) {
            _buf_len = 0;
            _buf[0] = '\0';
            discard_line = true;
            return;
        }
        send(reinterpret_cast<const uint8_t *>(&c), 1);
        _buf[_buf_len++] = c;
        _buf[_buf_len] = '\0';
    }
}

static void daemon(void *args) {
    (void) args;
    enum class esc_state_e : uint8_t { NONE, ESC, CSI };
    esc_state_e esc_state = esc_state_e::NONE;
    size_t csi_param_len = 0;

    for (;;) {
        const auto lock = bsp_sys_enter_critical();
        const auto session = bsp_serial_session(_port);
        const bool reconnected = edit_session != session;
        edit_session = session;
        if (rx_session != session) {
            rx_session = session;
            rx_tail = rx_head;
            rx_overflow = false;
        }
        const bool overflow = rx_overflow;
        rx_overflow = false;
        const bool available = rx_head != rx_tail;
        const uint8_t c = available ? rx_bytes[rx_tail++ % sizeof(rx_bytes)] : 0;
        bsp_sys_exit_critical(lock);

        if (reconnected) {
            for (size_t i = 0; i < TERMINAL_CMD_MEM_SIZE; ++i) {
                _mem_len[i] = 0;
                _mem[i][0] = '\0';
            }
            mem_ptr = mem_cur_ptr = mem_count = 0;
        }
        if (reconnected || overflow) {
            _buf_len = 0;
            _buf[0] = '\0';
            discard_line = overflow;
            last_was_cr = false;
            esc_state = esc_state_e::NONE;
            csi_param_len = 0;
        }
        if (!available) {
            (void) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        if (discard_line) {
            input(static_cast<char>(c));
            continue;
        }

        if (esc_state == esc_state_e::ESC) {
            if (c == '[') {
                esc_state = esc_state_e::CSI;
                csi_param_len = 0;
                continue;
            }
            esc_state = esc_state_e::NONE;
            if (c == 0x1b) {
                esc_state = esc_state_e::ESC;
                continue;
            }
            input(static_cast<char>(c));
            continue;
        }

        if (esc_state == esc_state_e::CSI) {
            if (c >= 0x20 && c <= 0x3f) {
                ++csi_param_len;
                continue;
            }
            esc_state = esc_state_e::NONE;
            if (c >= 0x40 && c <= 0x7e) {
                if (csi_param_len == 0) {
                    if (c == 'A') handle_history_up();
                    else if (c == 'B') handle_history_down();
                }
                continue;
            }
            if (c == 0x1b) {
                esc_state = esc_state_e::ESC;
                continue;
            }
            input(static_cast<char>(c));
            continue;
        }

        if (c == 0x1b) {
            esc_state = esc_state_e::ESC;
            continue;
        }

        input(static_cast<char>(c));
    }
}

void terminal::init(const bsp_serial_t port, const int baudrate) {
    BSP_ASSERT(!_inited && !bsp_sys_in_isr());
    bsp_status_t baud_status = BSP_STATUS_OK;
    if (baudrate != -1 && static_cast<unsigned>(port) < BSP_UART_DEVICE_COUNT) {
        BSP_ASSERT(baudrate > 0);
        baud_status = bsp_uart_set_baudrate(port, static_cast<uint32_t>(baudrate));
    }
    _port = port;
    rx_session = edit_session = bsp_serial_session(port);
    _inited = true;
    BSP_ASSERT(bsp_serial_set_callback(port, [](bsp_serial_t, const uint8_t *data, size_t len) {
        const auto session = bsp_serial_session(_port);
        if (rx_session != session) {
            rx_session = session;
            rx_tail = rx_head;
            rx_overflow = false;
        }
        for (size_t i = 0; i < len; ++i) {
            if (data[i] == 3 && task_running && edit_session == session) {
                force_stop = true;
                task_running = false;
                continue;
            }
            if (static_cast<uint16_t>(rx_head - rx_tail) == sizeof(rx_bytes)) {
                rx_tail = rx_head;
                rx_overflow = true;
            }
            rx_bytes[rx_head++ % sizeof(rx_bytes)] = data[i];
        }
        if (const auto task = terminal_task.handle()) {
            BaseType_t wake = pdFALSE;
            vTaskNotifyGiveFromISR(task, &wake);
            portYIELD_FROM_ISR(wake);
        }
    }) == BSP_STATUS_OK);
    if (baud_status != BSP_STATUS_OK) info("UART baud rate change failed.\r\n");

    register_cmd("help", [](const auto &) {
        vTaskSuspendAll();
        const size_t count = cmd_count;
        (void) xTaskResumeAll();
        for (size_t idx = 0; idx < count; ++idx) {
            const auto &entry = cmds[idx];
            if (entry.help[0] == '\0')
                info("  %-10s\r\n", entry.name);
            else
                info("  %-10s - %s\r\n", entry.name, entry.help);
        }
    }, "Get help information for commands");
    register_cmd("clear", [](const auto &) {
        send(TERMINAL_CLEAR_ALL, sizeof(TERMINAL_CLEAR_ALL) - 1);
    }, "Clear the terminal screen");
    register_cmd("reboot", [](const auto &) {
        bsp_sys_reset();
    }, "reboot the system");

    BSP_ASSERT(!terminal_task && (terminal_task = os::task::create(daemon, nullptr, "terminal", 1024, os::task::Priority::MEDIUM)));
}

void terminal::register_cmd(std::string_view name, const std::function<void(const std::vector<std::string> &args)> &func, std::string_view help) {
    BSP_ASSERT(_inited && !bsp_sys_in_isr());
    BSP_ASSERT(!name.empty() && name.size() < MAX_CMD_NAME_LEN && help.size() < MAX_CMD_HELP_LEN && func);
    vTaskSuspendAll();
    bool duplicate = false;
    for (size_t idx = 0; idx < cmd_count; ++idx) {
        if (name == cmds[idx].name) {
            duplicate = true;
            break;
        }
    }
    const bool ok = !duplicate && cmd_count < MAX_COMMANDS;
    if (ok) {
        auto &entry = cmds[cmd_count];
        std::memcpy(entry.name, name.data(), name.size());
        entry.name[name.size()] = '\0';
        if (!help.empty()) std::memcpy(entry.help, help.data(), help.size());
        entry.help[help.size()] = '\0';
        entry.func = func;
        ++cmd_count;
    }
    (void) xTaskResumeAll();
    BSP_ASSERT(ok);
}
