#include "utils/logger.h"
#include "utils/terminal.h"
#include "bsp/flash.h"
#include "log_record.h"

namespace {
void send_sanitized(std::string_view text) {
    static constexpr char hex[] = "0123456789ABCDEF";
    std::size_t chunk_start = 0;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const auto c = static_cast<std::uint8_t>(text[i]);
        if (c < 0x20 || c == 0x7f) {
            if (i > chunk_start) {
                terminal::send(reinterpret_cast<const std::uint8_t *>(text.data() + chunk_start), i - chunk_start);
            }
            const std::uint8_t esc[4] = {
                '\\', 'x', static_cast<std::uint8_t>(hex[c >> 4]), static_cast<std::uint8_t>(hex[c & 0x0f])
            };
            terminal::send(esc, sizeof(esc));
            chunk_start = i + 1;
        }
    }
    if (chunk_start < text.size()) {
        terminal::send(reinterpret_cast<const std::uint8_t *>(text.data() + chunk_start), text.size() - chunk_start);
    }
}
}

void logger::register_terminal_commands() {
    terminal::register_cmd("log", [](const auto &args) {
        if (args.size() != 2 || args[1] != "tail") {
            terminal::info("Usage: log tail\r\n");
            return;
        }
        alignas(4) static std::uint8_t tail[2 * detail::record_size];
        std::size_t size = 0;
        if (bsp_flash_log_tail(tail, sizeof(tail), &size) != BSP_STATUS_OK) {
            terminal::info("Flash log read failed.\r\n");
            return;
        }
        if (size == 0) {
            terminal::info("Flash log is empty.\r\n");
            return;
        }
        const std::span<const std::uint8_t> bytes{tail, size};
        bool found = false;
        for (std::size_t pos = 0; pos + detail::record_header_size <= size && terminal::running();) {
            detail::record_view_t row;
            const auto length = detail::decode_record(bytes.subspan(pos), row);
            if (length == 0) {
                pos += 4;
                continue;
            }
            found = true;
            const char *level = row.level == ERROR ? "ERROR" : row.level == WARNING ? "WARNING" : "INFO";
            terminal::info("boot %lu  %lu ms  %s <", static_cast<unsigned long>(row.boot_id),
                           static_cast<unsigned long>(row.time_ms), level);
            send_sanitized(row.task);
            terminal::info("> ");
            send_sanitized(row.message);
            terminal::info("\r\n");
            pos += length;
        }
        if (!found && terminal::running()) terminal::info("No complete record in log tail.\r\n");
    }, "Show the last 512 bytes of persisted logs");
}
